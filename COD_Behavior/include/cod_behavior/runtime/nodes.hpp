#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/node.hpp>

namespace cod_behavior {
void registerNavigation(BT::BehaviorTreeFactory &factory, const rclcpp::Node::SharedPtr &node);
void registerPatrol(BT::BehaviorTreeFactory &factory);
void registerReferee(BT::BehaviorTreeFactory &factory, const rclcpp::Node::SharedPtr &node);
void registerPursuit(BT::BehaviorTreeFactory &factory, const rclcpp::Node::SharedPtr &node);
}  // namespace cod_behavior
