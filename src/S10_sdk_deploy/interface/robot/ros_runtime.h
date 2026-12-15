#pragma once

#include <memory>

#ifndef S10_ONBOARD_RCL
namespace rclcpp { class Node; }
#endif
namespace s10 {
#ifdef S10_ONBOARD_RCL
struct Node;
using NodePtr = std::shared_ptr<Node>;
#else
using NodePtr = std::shared_ptr<rclcpp::Node>;
#endif
void init();
NodePtr make_node();
void spin(const NodePtr &node);
void spin_some(const NodePtr &node);
bool ok();
void shutdown();
}  // namespace s10
