#include "ros_topics.h"
#include <chrono>
#include <iostream>
#include <thread>

// Interoperate with an independently built rclpy peer on isolated test names.
// No hardware interface, controller, real topic or policy is instantiated.
struct Probe {
    unsigned seen = 0;
    void joints(const s10::Joints *v) {
        if (v->data.joints_data[15].data_id == 428 && s10::seconds(v->header.stamp) == 12.5)
            seen |= 1;
    }
    void imu(const s10::Imu *v) {
        if (v->data.acc_z == 8.5f) seen |= 2;
    }
    void power(const s10::Battery *v) {
        const auto *item = s10::first_battery(*v);
        if (!item) seen |= 4;
        else if (item->battery_level == 83 && item->battery_temperature.size == 2) seen |= 8;
    }
    void steer(const s10::Steer *v) {
        if (v->data.yaw == -.125f) seen |= 16;
    }
    void key(const s10::Key *v) {
        if (s10::key_text(*v) == "test-回环") seen |= 32;
    }
};

int main() {
    using namespace std::chrono;
    s10::init();
    auto node = s10::make_node();
    Probe p;
    auto joints = s10::listen(node, "/s10_qa/joints", &p, &Probe::joints);
    auto imu = s10::listen(node, "/s10_qa/imu", &p, &Probe::imu);
    auto power = s10::listen(node, "/s10_qa/power", &p, &Probe::power);
    auto steer = s10::listen(node, "/s10_qa/steer", &p, &Probe::steer);
    auto key = s10::listen(node, "/s10_qa/key", &p, &Probe::key);
    auto reply = s10::command_publisher(node, "/s10_qa/ack");
    const auto end = steady_clock::now() + seconds(15);
    while (p.seen != 63 && steady_clock::now() < end && s10::ok()) {
        s10::spin_some(node);
        std::this_thread::sleep_for(milliseconds(2));
    }
    std::cout << "callback mask " << p.seen << std::endl;
    if (p.seen != 63) return 1;
    // Exercise unsubscribe and wait set resize with no control values.
    key.reset();
    s10::spin_some(node);
    s10::JointCommand ack{};
    ack.header.frame_id = p.seen;
    ack.data.joints_data[15].data_id = 429;
    for (int i = 0; i < 12 && s10::ok(); ++i) {
        reply(ack);
        std::this_thread::sleep_for(milliseconds(10));
    }
    s10::spin(node);  // the peer sends SIGINT after receiving the acknowledgement
    s10::shutdown();
    return 0;
}
