#pragma once

#include "ros_runtime.h"
#include <functional>
#include <string>

#ifdef S10_ONBOARD_RCL
#include <drdds/msg/battery_data.h>
#include <drdds/msg/imu_data.h>
#include <drdds/msg/joints_data.h>
#include <drdds/msg/joints_data_cmd.h>
#include <drdds/msg/steer.h>
#include <std_msgs/msg/string.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#else
#include <drdds/msg/battery_data.hpp>
#include <drdds/msg/imu_data.hpp>
#include <drdds/msg/joints_data.hpp>
#include <drdds/msg/joints_data_cmd.hpp>
#include <drdds/msg/steer.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp/rclcpp.hpp>
#endif

namespace s10 {
// The connection owns the subscription. The payload is valid only in its callback.
using Listener = std::shared_ptr<void>;
constexpr size_t depth = 10;

#ifdef S10_ONBOARD_RCL
using Joints = drdds__msg__JointsData;
using Imu = drdds__msg__ImuData;
using Battery = drdds__msg__BatteryData;
using Steer = drdds__msg__Steer;
using Key = std_msgs__msg__String;
using JointCommand = drdds__msg__JointsDataCmd;
inline auto first_battery(const Battery &msg) {
    return msg.data.size ? msg.data.data : nullptr;
}
inline std::string key_text(const Key &msg) {
    return msg.data.size ? std::string(msg.data.data, msg.data.size) : std::string();
}
inline double seconds(const builtin_interfaces__msg__Time &stamp) {
    return static_cast<double>(int64_t(stamp.sec) * 1000000000LL + stamp.nanosec) / 1e9;
}

using Callback = std::function<void(const void *)>;
Listener subscribe(const NodePtr &, const char *, const rosidl_message_type_support_t *,
                   std::shared_ptr<void> buffer, Callback);

// Use the generated initializers and finalizers (including variable-length fields).
template<typename T> struct Message;
#define S10_SUBSCRIPTION(Package, Name)                                      \
    template<> struct Message<Package##__msg__##Name> {                      \
        static auto type() { return ROSIDL_GET_MSG_TYPE_SUPPORT(Package, msg, Name); } \
        static auto allocate() {                                            \
            return std::shared_ptr<void>(Package##__msg__##Name##__create(), \
                                         Package##__msg__##Name##__destroy); \
        }                                                                  \
    }
S10_SUBSCRIPTION(drdds, JointsData);
S10_SUBSCRIPTION(drdds, ImuData);
S10_SUBSCRIPTION(drdds, BatteryData);
S10_SUBSCRIPTION(drdds, Steer);
S10_SUBSCRIPTION(std_msgs, String);
#undef S10_SUBSCRIPTION

template<typename Owner, typename Msg>
Listener listen(const NodePtr &node, const char *name, Owner *owner, void (Owner::*member)(const Msg *)) {
    return subscribe(node, name, Message<Msg>::type(), Message<Msg>::allocate(),
                     [=](const void *value) { (owner->*member)(static_cast<const Msg *>(value)); });
}
#else
using Joints = drdds::msg::JointsData;
using Imu = drdds::msg::ImuData;
using Battery = drdds::msg::BatteryData;
using Steer = drdds::msg::Steer;
using Key = std_msgs::msg::String;
using JointCommand = drdds::msg::JointsDataCmd;
inline auto first_battery(const Battery &msg) {
    return msg.data.empty() ? nullptr : &msg.data.front();
}
inline const std::string &key_text(const Key &msg) { return msg.data; }
inline double seconds(const builtin_interfaces::msg::Time &stamp) {
    return rclcpp::Time(stamp).seconds();
}
template<typename Owner, typename Msg>
Listener listen(const NodePtr &node, const char *name, Owner *owner, void (Owner::*member)(const Msg *)) {
    return node->create_subscription<Msg>(name, depth, [=](std::shared_ptr<const Msg> msg) {
        (owner->*member)(msg.get());
    });
}
#endif

using SendCommand = std::function<void(const JointCommand &)>;
#ifdef S10_ONBOARD_RCL
SendCommand command_publisher(const NodePtr &, const char *);
#else
inline SendCommand command_publisher(const NodePtr &node, const char *topic) {
    auto pub = node->create_publisher<JointCommand>(topic, depth);
    return [pub](const JointCommand &message) { pub->publish(message); };
}
#endif
}  // namespace s10
