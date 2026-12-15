#pragma once

#include "ros_runtime.h"
namespace interface { class RobotInterface; }
#include "user_command_interface.h"

class UdpServer;
namespace s10 {
using Input = std::shared_ptr<interface::UserCommandInterface>;
std::shared_ptr<interface::RobotInterface> make_robot();
Input make_gamepad(types::RobotName name, std::shared_ptr<UdpServer> &server);
Input make_keyboard(types::RobotName name);
Input make_dds(types::RobotName name);
void attach_dds(const Input &input, const NodePtr &node);
}  // namespace s10
