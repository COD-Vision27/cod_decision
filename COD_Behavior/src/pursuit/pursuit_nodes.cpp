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

// Adapted for COD: validate live inputs, handle Nav2 updates and register in tree_1.
#include "pursuit_nodes.hpp"
#include "cod_behavior/runtime/nodes.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "nav2_util/node_utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using nav2_util::declare_parameter_if_not_declared;
namespace cod_behavior
{
namespace
{
bool fresh(const rclcpp::Time & now, const builtin_interfaces::msg::Time & stamp, double timeout)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) {
    return false;
  }
  const rclcpp::Time time(stamp);
  const double age = (now - time).seconds();
  return time.nanoseconds() != 0 && age >= -0.05 && age <= timeout;
}
}  // namespace

IsTargetValid::IsTargetValid(
  const std::string & name, const BT::NodeConfig & config, const rclcpp::Node::SharedPtr & node)
: BT::ConditionNode(name, config), node_(node)
{
  declare_parameter_if_not_declared(node_, "pursuit.enabled", rclcpp::ParameterValue(true));
  if (!node_->get_parameter("pursuit.enabled").as_bool()) {
    return;
  }
  declare_parameter_if_not_declared(node_, "pursuit.target_timeout", rclcpp::ParameterValue(0.3));
  declare_parameter_if_not_declared(node_, "pursuit.costmap_timeout", rclcpp::ParameterValue(2.0));
  target_timeout_ = node_->get_parameter("pursuit.target_timeout").as_double();
  costmap_timeout_ = node_->get_parameter("pursuit.costmap_timeout").as_double();
  if (!std::isfinite(target_timeout_) || target_timeout_ <= 0 ||
      !std::isfinite(costmap_timeout_) || costmap_timeout_ <= 0) {
    throw std::invalid_argument("pursuit timeouts must be finite and positive");
  }

  target_sub_ = node_->create_subscription<Target>(
    "/tracker/target", rclcpp::SensorDataQoS().keep_last(1),
    [this](Target::ConstSharedPtr msg) {
      target_ = msg;
      last_target_ = std::chrono::steady_clock::now();
    });
  grid_sub_ = node_->create_subscription<Grid>(
    "/global_costmap/costmap", rclcpp::QoS(1).reliable().transient_local(),
    [this](Grid::UniquePtr msg) {
      const auto & i = msg->info;
      const auto & q = i.origin.orientation;
      if (msg->header.frame_id != "map" || msg->header.stamp.sec < 0 ||
          msg->header.stamp.nanosec >= 1000000000u || !i.width || !i.height ||
          !std::isfinite(i.resolution) || i.resolution <= 0 ||
          !std::isfinite(i.origin.position.x) || !std::isfinite(i.origin.position.y) ||
          !(std::abs(q.x) + std::abs(q.y) + std::abs(q.z) < 1e-6) ||
          msg->data.size() != static_cast<size_t>(i.width) * i.height) {
        grid_.reset();
        return;
      }
      grid_ = std::move(msg);
      last_map_ = std::chrono::steady_clock::now();
    });
  update_sub_ = node_->create_subscription<GridUpdate>(
    "/global_costmap/costmap_updates", rclcpp::QoS(10).reliable(),
    [this](GridUpdate::ConstSharedPtr msg) { applyUpdate(*msg); });
}

void IsTargetValid::applyUpdate(const GridUpdate & update)
{
  if (!grid_ || update.header.frame_id != grid_->header.frame_id ||
      update.header.stamp.sec < 0 || update.header.stamp.nanosec >= 1000000000u ||
      rclcpp::Time(update.header.stamp) < rclcpp::Time(grid_->header.stamp)) {
    return;
  }
  const auto & info = grid_->info;
  if (update.x < 0 || update.y < 0 || !update.width || !update.height ||
      static_cast<size_t>(update.x) + update.width > info.width ||
      static_cast<size_t>(update.y) + update.height > info.height ||
      update.data.size() != static_cast<size_t>(update.width) * update.height) {
    grid_.reset();
    return;
  }
  for (size_t row = 0; row < update.height; ++row) {
    const size_t offset = (row + update.y) * info.width + update.x;
    std::copy_n(update.data.begin() + row * update.width, update.width, grid_->data.begin() + offset);
  }
  grid_->header.stamp = update.header.stamp;
  last_map_ = std::chrono::steady_clock::now();
}

BT::PortsList IsTargetValid::providedPorts()
{
  return {BT::OutputPort<Target>("tracker_port"), BT::OutputPort<Grid::ConstSharedPtr>("costmap_port")};
}

BT::NodeStatus IsTargetValid::tick()
{
  if (!target_ || !target_->tracking || target_->header.frame_id.empty() || !grid_) {
    return BT::NodeStatus::FAILURE;
  }
  const auto & p = target_->position;
  const auto now = node_->now();
  const auto steady = std::chrono::steady_clock::now();
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !fresh(now, target_->header.stamp, target_timeout_) ||
      !fresh(now, grid_->header.stamp, costmap_timeout_) ||
      steady - last_target_ > std::chrono::duration<double>(target_timeout_) ||
      steady - last_map_ > std::chrono::duration<double>(costmap_timeout_)) {
    return BT::NodeStatus::FAILURE;
  }
  setOutput("tracker_port", *target_);
  setOutput("costmap_port", Grid::ConstSharedPtr(grid_));
  return BT::NodeStatus::SUCCESS;
}

CalculateAttackPoseAction::CalculateAttackPoseAction(
  const std::string & name, const BT::NodeConfig & config, const rclcpp::Node::SharedPtr & node)
: BT::SyncActionNode(name, config), node_(node), tf_buffer_(node->get_clock()),
  tf_listener_(tf_buffer_, node)
{
  declare_parameter_if_not_declared(node_, name + ".attack_radius", rclcpp::ParameterValue(0.5));
  declare_parameter_if_not_declared(node_, name + ".num_sectors", rclcpp::ParameterValue(36));
  declare_parameter_if_not_declared(node_, name + ".cost_threshold", rclcpp::ParameterValue(50));
  declare_parameter_if_not_declared(
    node_, name + ".robot_base_frame", rclcpp::ParameterValue("base_link"));
  declare_parameter_if_not_declared(
    node_, name + ".transform_tolerance", rclcpp::ParameterValue(0.01));
  declare_parameter_if_not_declared(
    node_, name + ".max_visualization_distance", rclcpp::ParameterValue(6.0));
  declare_parameter_if_not_declared(
    node_, name + ".marker_scale_base", rclcpp::ParameterValue(0.2));
  declare_parameter_if_not_declared(node_, name + ".visualize", rclcpp::ParameterValue(false));

  node_->get_parameter(name + ".attack_radius", params_.planner.attack_radius);
  node_->get_parameter(name + ".num_sectors", params_.planner.num_sectors);
  node_->get_parameter(name + ".cost_threshold", params_.planner.cost_threshold);
  node_->get_parameter(name + ".robot_base_frame", params_.robot_base_frame);
  node_->get_parameter(name + ".transform_tolerance", params_.transform_tolerance);
  node_->get_parameter(name + ".max_visualization_distance", params_.max_visualization_distance);
  node_->get_parameter(name + ".marker_scale_base", params_.marker_scale_base);
  node_->get_parameter(name + ".visualize", params_.visualize);
  params_.planner.validate();
  if (params_.robot_base_frame.empty() || !std::isfinite(params_.transform_tolerance) ||
      params_.transform_tolerance < 0 || !(params_.max_visualization_distance > 0) ||
      !(params_.marker_scale_base > 0)) {
    throw std::invalid_argument("Invalid CalculateAttackPose parameters");
  }
  if (params_.visualize) {
    marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
      getInput<std::string>("topic_name").value(), 1);
  }
}

BT::PortsList CalculateAttackPoseAction::providedPorts()
{
  return {
    BT::InputPort<Grid::ConstSharedPtr>("costmap_port"),
    BT::InputPort<Target>("tracker_port"),
    BT::InputPort<std::string>("topic_name", "/debug_attack_pose", "RViz marker topic"),
    BT::OutputPort<PoseStamped>("goal"),
  };
}

BT::NodeStatus CalculateAttackPoseAction::tick()
{
  const auto grid = getInput<Grid::ConstSharedPtr>("costmap_port");
  const auto target = getInput<Target>("tracker_port");
  if (!grid || !*grid || !target || !target->tracking) {
    return BT::NodeStatus::FAILURE;
  }
  const auto & costmap = **grid;
  PointStamped enemy, measured;
  measured.header = target->header;
  measured.point = target->position;
  Point robot;
  try {
    const auto timeout = tf2::durationFromSec(params_.transform_tolerance);
    enemy = tf_buffer_.transform(measured, costmap.header.frame_id, timeout);
    const auto tf = tf_buffer_.lookupTransform(
      costmap.header.frame_id, params_.robot_base_frame, tf2::TimePointZero, timeout);
    // 静态 TF 的时间戳为 0。动态 TF 停更时不能继续使用缓存位姿。
    if (rclcpp::Time(tf.header.stamp).nanoseconds() != 0 &&
        !fresh(node_->now(), tf.header.stamp, 0.5)) {
      return BT::NodeStatus::FAILURE;
    }
    robot.x = tf.transform.translation.x;
    robot.y = tf.transform.translation.y;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "追击 TF 不可用: %s", ex.what());
    return BT::NodeStatus::FAILURE;
  }

  const auto plan = calculateAttackPose(enemy.point, robot, costmap, params_.planner);
  if (plan.candidates.empty()) return BT::NodeStatus::FAILURE;
  const auto now = std::chrono::steady_clock::now();
  if (marker_pub_ && now - last_visualization_ >= std::chrono::milliseconds(200)) {
    visualization_msgs::msg::MarkerArray markers;
    createVisualizationMarkers(markers, enemy.point, plan, robot, costmap.header.frame_id);
    for (auto & marker : markers.markers) {
      marker.pose.orientation.w = 1.0;
      marker.lifetime = rclcpp::Duration::from_seconds(0.5);
    }
    marker_pub_->publish(markers);
    last_visualization_ = now;
  }
  if (!plan.goal) return BT::NodeStatus::FAILURE;
  PoseStamped goal;
  goal.header.frame_id = enemy.header.frame_id;
  goal.header.stamp = node_->now();
  goal.pose = *plan.goal;
  setOutput("goal", goal);
  return BT::NodeStatus::SUCCESS;
}

void registerPursuit(BT::BehaviorTreeFactory & factory, const rclcpp::Node::SharedPtr & node)
{
  factory.registerNodeType<IsTargetValid>("IsTargetValid", node);
  factory.registerNodeType<CalculateAttackPoseAction>("CalculateAttackPose", node);
}
}  // namespace cod_behavior
