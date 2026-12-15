#include "devices.h"
#include "robot_interface.h"
#include "dds_command_interface.hpp"
#include "hardware/s10_interface.hpp"

namespace s10 {
#ifndef S10_ONBOARD_RCL
void init() { rclcpp::init(0, nullptr); }
NodePtr make_node() { return std::make_shared<rclcpp::Node>("rl_deploy"); }
void spin(const NodePtr &node) { rclcpp::spin(node); }
void spin_some(const NodePtr &node) { rclcpp::spin_some(node); }
bool ok() { return rclcpp::ok(); }
void shutdown() { rclcpp::shutdown(); }
#endif

std::shared_ptr<interface::RobotInterface> make_robot() {
    return std::make_shared<S10Interface>("S10");
}

Input make_dds(types::RobotName name) {
    return std::make_shared<DdsCommandInterface>(name);
}

void attach_dds(const Input &input, const NodePtr &node) {
    if (auto dds = std::dynamic_pointer_cast<DdsCommandInterface>(input)) {
        dds->SetNode(node);
    }
}
}  // namespace s10
