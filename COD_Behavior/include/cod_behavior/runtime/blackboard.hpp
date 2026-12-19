#pragma once

#include <behaviortree_cpp/blackboard.h>
#include <rclcpp/node.hpp>

namespace cod_behavior {
std::string treePath(const rclcpp::Node::SharedPtr &node);
BT::Blackboard::Ptr createBlackboard(const rclcpp::Node::SharedPtr &node);
}  // namespace cod_behavior
