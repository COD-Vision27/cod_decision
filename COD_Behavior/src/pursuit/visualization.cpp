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

#include "pursuit_nodes.hpp"

#include <algorithm>
#include <cmath>

namespace cod_behavior
{
void CalculateAttackPoseAction::createVisualizationMarkers(
  visualization_msgs::msg::MarkerArray & msg, const Point & enemy_position,
  const AttackPlan & plan, const Point & robot_position, const std::string & frame)
{
  msg.markers.clear();

  // Enemy marker
  visualization_msgs::msg::Marker enemy_marker;
  enemy_marker.header.frame_id = frame;
  enemy_marker.ns = "enemy";
  enemy_marker.id = 0;
  enemy_marker.type = visualization_msgs::msg::Marker::SPHERE;
  enemy_marker.pose.position = enemy_position;
  enemy_marker.scale.x = enemy_marker.scale.y = enemy_marker.scale.z = 0.3;
  enemy_marker.color.b = 1.0;
  enemy_marker.color.a = 1.0;
  msg.markers.push_back(enemy_marker);

  // 无可用点时保留目标和范围，清除上一帧的选中点。
  visualization_msgs::msg::Marker best_marker;
  best_marker.header.frame_id = frame;
  best_marker.ns = "best";
  best_marker.id = 0;
  best_marker.type = visualization_msgs::msg::Marker::SPHERE;
  if (!plan.goal) {
    best_marker.action = visualization_msgs::msg::Marker::DELETE;
  } else {
    best_marker.pose.position = plan.goal->position;
  }
  best_marker.scale.x = best_marker.scale.y = best_marker.scale.z = 0.4;
  best_marker.color.g = 1.0;
  best_marker.color.a = 1.0;
  msg.markers.push_back(best_marker);

  // Candidate markers
  for (size_t i = 0; i < plan.candidates.size(); ++i) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame;
    marker.ns = "candidates";
    marker.id = i;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.pose.position = plan.candidates[i].position;

    const int cost = plan.candidates[i].cost;

    // Visual properties
    marker.scale.x = marker.scale.y = marker.scale.z =
      params_.marker_scale_base + (cost / 100.0) * 0.3;

    const double distance =
      std::hypot(plan.candidates[i].position.x - robot_position.x, plan.candidates[i].position.y - robot_position.y);
    const float alpha =
      0.5 + 0.5 * (1.0 - std::min(distance / params_.max_visualization_distance, 1.0));

    marker.color.r = 1.0;
    marker.color.a = alpha;

    if (!plan.candidates[i].feasible) {
      marker.color.a *= 0.3;
    }

    msg.markers.push_back(marker);
  }

  // Range circle
  visualization_msgs::msg::Marker circle;
  circle.header.frame_id = frame;
  circle.ns = "range";
  circle.id = 0;
  circle.type = visualization_msgs::msg::Marker::LINE_STRIP;
  circle.pose.position.z = 0.05;
  circle.scale.x = 0.05;
  circle.color.b = 1.0;
  circle.color.g = 0.35;
  circle.color.a = 1.0;

  constexpr int circle_points = 96;
  for (int i = 0; i <= circle_points; ++i) {
    const double angle = i * 2 * M_PI / circle_points;
    Point p;
    p.x = enemy_position.x + params_.planner.attack_radius * cos(angle);
    p.y = enemy_position.y + params_.planner.attack_radius * sin(angle);
    circle.points.push_back(p);
  }
  msg.markers.push_back(circle);
}

}  // namespace cod_behavior
