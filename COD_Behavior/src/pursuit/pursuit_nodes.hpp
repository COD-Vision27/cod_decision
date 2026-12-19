// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Adapted for COD: register directly with the local factory and share the costmap cache.
#pragma once

#include "cod_behavior/pursuit/attack_pose_planner.hpp"
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "auto_aim_interfaces/msg/target.hpp"
#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "map_msgs/msg/occupancy_grid_update.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace cod_behavior
{
using PointStamped = geometry_msgs::msg::PointStamped;
using Point = geometry_msgs::msg::Point;
using PoseStamped = geometry_msgs::msg::PoseStamped;
using Target = auto_aim_interfaces::msg::Target;
using Grid = nav_msgs::msg::OccupancyGrid;
using GridUpdate = map_msgs::msg::OccupancyGridUpdate;

// 订阅回调与 tick() 由 tree_1 的单线程主循环依次执行。
class IsTargetValid : public BT::ConditionNode
{
public:
  IsTargetValid(
    const std::string & name, const BT::NodeConfig & config, const rclcpp::Node::SharedPtr & node);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  void applyUpdate(const GridUpdate & update);

  rclcpp::Node::SharedPtr node_;
  Target::ConstSharedPtr target_;
  Grid::SharedPtr grid_;
  double target_timeout_, costmap_timeout_;
  std::chrono::steady_clock::time_point last_target_, last_map_;
  rclcpp::Subscription<Target>::SharedPtr target_sub_;
  rclcpp::Subscription<Grid>::SharedPtr grid_sub_;
  rclcpp::Subscription<GridUpdate>::SharedPtr update_sub_;
};

class CalculateAttackPoseAction : public BT::SyncActionNode
{
public:
  CalculateAttackPoseAction(
    const std::string & name, const BT::NodeConfig & config, const rclcpp::Node::SharedPtr & node);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  struct Parameters
  {
    AttackPoseConfig planner;
    std::string robot_base_frame;
    double transform_tolerance;
    double max_visualization_distance;
    double marker_scale_base;
    bool visualize;
  };

  void createVisualizationMarkers(
    visualization_msgs::msg::MarkerArray & msg, const Point & enemy_position,
    const AttackPlan & plan, const Point & robot_position, const std::string & frame);

  rclcpp::Node::SharedPtr node_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  Parameters params_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  std::chrono::steady_clock::time_point last_visualization_{};
};
}  // namespace cod_behavior
