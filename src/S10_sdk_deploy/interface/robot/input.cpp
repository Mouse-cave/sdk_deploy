#include "devices.h"
#include "keyboard_interface.hpp"
#include "udp_server.hpp"

namespace s10 {
Input make_keyboard(types::RobotName name) {
    return std::make_shared<KeyboardInterface>(name);
}

Input make_gamepad(types::RobotName name, std::shared_ptr<UdpServer> &server) {
    auto gamepad = std::make_shared<GamepadInterface>(name);
    server = std::make_shared<UdpServer>(gamepad.get());
    return gamepad;
}
}  // namespace s10
