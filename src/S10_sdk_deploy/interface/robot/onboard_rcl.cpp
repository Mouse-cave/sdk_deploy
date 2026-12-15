#include "ros_topics.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <algorithm>
#include <atomic>
#include <csignal>
#include <stdexcept>
#include <vector>

namespace s10 {
namespace {
void check(rcl_ret_t status, const char *operation) {
    if (status == RCL_RET_OK) return;
    const auto text = std::string(operation) + ": " + rcl_get_error_string().str;
    rcl_reset_error();
    throw std::runtime_error(text);
}
void finish(rcl_ret_t status) noexcept {
    if (status != RCL_RET_OK) rcl_reset_error();
}

struct Context {
    rcl_context_t handle = rcl_get_zero_initialized_context();
    Context() {
        auto options = rcl_get_zero_initialized_init_options();
        check(rcl_init_options_init(&options, rcl_get_default_allocator()), "rcl_init_options_init");
        const auto rc = rcl_init(0, nullptr, &options, &handle);
        finish(rcl_init_options_fini(&options));
        check(rc, "rcl_init");
    }
    ~Context() {
        finish(rcl_shutdown(&handle));
        finish(rcl_context_fini(&handle));
    }
};

std::shared_ptr<Context> context;
std::atomic<bool> running{false};
static_assert(std::atomic<bool>::is_always_lock_free);
void on_signal(int) { running.store(false, std::memory_order_relaxed); }
using Handler = void (*)(int);
Handler old_interrupt, old_terminate;
struct Subscription;
}  // namespace

struct Node {
    std::shared_ptr<Context> owner;
    rcl_node_t handle = rcl_get_zero_initialized_node();
    rcl_wait_set_t waits = rcl_get_zero_initialized_wait_set();
    std::vector<std::weak_ptr<Subscription>> listeners;

    explicit Node(std::shared_ptr<Context> ctx) : owner(std::move(ctx)) {
        if (!owner) throw std::logic_error("Call s10::init before make_node");
        auto opts = rcl_node_get_default_options();
        check(rcl_node_init(&handle, "rl_deploy", "", &owner->handle, &opts), "rcl_node_init");
        const auto rc = rcl_wait_set_init(&waits, 1, 0, 0, 0, 0, 0, &owner->handle,
                                          rcl_get_default_allocator());
        if (rc != RCL_RET_OK) {
            finish(rcl_node_fini(&handle));
            check(rc, "rcl_wait_set_init");
        }
    }
    ~Node() {
        finish(rcl_wait_set_fini(&waits));
        finish(rcl_node_fini(&handle));
    }
};

namespace {
struct Subscription {
    NodePtr node;
    rcl_subscription_t handle = rcl_get_zero_initialized_subscription();
    std::shared_ptr<void> message;
    Callback deliver;
    Subscription(NodePtr n, const char *name, const rosidl_message_type_support_t *type,
                 std::shared_ptr<void> buffer, Callback callback)
        : node(std::move(n)), message(std::move(buffer)), deliver(std::move(callback)) {
        if (!message) throw std::bad_alloc();
        auto opts = rcl_subscription_get_default_options();
        opts.qos.depth = depth;
        check(rcl_subscription_init(&handle, &node->handle, type, name, &opts), name);
    }
    ~Subscription() { finish(rcl_subscription_fini(&handle, &node->handle)); }
};

struct Publisher {
    NodePtr node;
    rcl_publisher_t handle = rcl_get_zero_initialized_publisher();
    Publisher(NodePtr n, const char *topic) : node(std::move(n)) {
        auto opts = rcl_publisher_get_default_options();
        opts.qos.depth = depth;
        const auto *type = ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, JointsDataCmd);
        check(rcl_publisher_init(&handle, &node->handle, type, topic, &opts), topic);
    }
    ~Publisher() { finish(rcl_publisher_fini(&handle, &node->handle)); }
};

// Single-threaded dispatch. Connections are established before spinning, as in
// the original state machine. Retain each live subscription until dispatch ends.
void dispatch(Node &node, int64_t timeout) {
    auto &set = node.waits;
    auto &listeners = node.listeners;
    listeners.erase(std::remove_if(listeners.begin(), listeners.end(),
        [](const auto &slot) { return slot.expired(); }), listeners.end());
    if (listeners.empty()) return;
    check(rcl_wait_set_clear(&set), "rcl_wait_set_clear");
    if (set.size_of_subscriptions != listeners.size()) {
        check(rcl_wait_set_resize(&set, listeners.size(), 0, 0, 0, 0, 0), "rcl_wait_set_resize");
    }
    for (const auto &slot : listeners) {
        if (auto sub = slot.lock())
            check(rcl_wait_set_add_subscription(&set, &sub->handle, nullptr), "add subscription");
    }
    const auto result = rcl_wait(&set, timeout);
    if (result == RCL_RET_TIMEOUT || !ok()) return;
    check(result, "rcl_wait");
    for (size_t i = 0; i < listeners.size() && ok(); ++i) {
        if (!set.subscriptions[i]) continue;
        if (auto sub = listeners[i].lock()) {
            const auto rc = rcl_take(&sub->handle, sub->message.get(), nullptr, nullptr);
            if (rc == RCL_RET_SUBSCRIPTION_TAKE_FAILED) continue;
            check(rc, "rcl_take");
            sub->deliver(sub->message.get());
        }
    }
}
}  // namespace

void init() {
    if (context) throw std::logic_error("s10::init already called");
    context = std::make_shared<Context>();
    running = true;
    old_interrupt = std::signal(SIGINT, on_signal);
    old_terminate = std::signal(SIGTERM, on_signal);
}
NodePtr make_node() { return std::make_shared<Node>(context); }
bool ok() { return running.load(std::memory_order_relaxed); }
void spin(const NodePtr &node) {
    while (ok()) dispatch(*node, 20'000'000);
}
void spin_some(const NodePtr &node) {
    if (!ok()) throw std::runtime_error("ROS context stopped");
    dispatch(*node, 0);
}
void shutdown() {
    running = false;
    if (!context) return;
    std::signal(SIGINT, old_interrupt);
    std::signal(SIGTERM, old_terminate);
    context.reset();
}
Listener subscribe(const NodePtr &node, const char *name, const rosidl_message_type_support_t *type,
                   std::shared_ptr<void> buffer, Callback callback) {
    auto sub = std::make_shared<Subscription>(node, name, type, std::move(buffer), std::move(callback));
    node->listeners.push_back(sub);
    return sub;
}
SendCommand command_publisher(const NodePtr &node, const char *name) {
    auto pub = std::make_shared<Publisher>(node, name);
    return [pub](const JointCommand &cmd) {
        check(rcl_publish(&pub->handle, &cmd, nullptr), "rcl_publish");
    };
}
}  // namespace s10
