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

#include "cod_behavior/pursuit/attack_pose_planner.hpp"

#include <cmath>
#include <numbers>
#include <stdexcept>

namespace cod_behavior
{
namespace
{
using Point = geometry_msgs::msg::Point;
using Grid = nav_msgs::msg::OccupancyGrid;

// Nav2 全局栅格的坐标轴与 map 平行。先检查浮点范围，避免负坐标截断到第 0 格。
int costAt(const Grid & grid, const Point & p)
{
  const auto & info = grid.info;
  const double x = (p.x - info.origin.position.x) / info.resolution;
  const double y = (p.y - info.origin.position.y) / info.resolution;
  if (!(x >= 0 && y >= 0 && x < info.width && y < info.height)) {
    return -1;
  }
  return grid.data[static_cast<size_t>(y) * info.width + static_cast<size_t>(x)];
}

}  // namespace

void AttackPoseConfig::validate() const
{
  if (!std::isfinite(attack_radius) || attack_radius <= 0 ||
      num_sectors < 1 || num_sectors > 360 || cost_threshold < 0 || cost_threshold >= 100) {
    throw std::invalid_argument("Invalid attack pose sampling parameters");
  }
}

AttackPlan calculateAttackPose(
  const Point & enemy, const Point & robot, const Grid & grid, const AttackPoseConfig & config)
{
  config.validate();
  AttackPlan plan;
  const auto & info = grid.info;
  if (!std::isfinite(robot.x) || !std::isfinite(robot.y) ||
      !std::isfinite(enemy.x) || !std::isfinite(enemy.y) ||
      !std::isfinite(info.resolution) || info.resolution <= 0 || !info.width || !info.height ||
      grid.data.size() != static_cast<size_t>(info.width) * info.height) {
    return plan;
  }

  plan.candidates.reserve(config.num_sectors);
  double best_distance_squared = 0;
  for (int i = 0; i < config.num_sectors; ++i) {
    const double angle = i * 2 * std::numbers::pi / config.num_sectors;
    Point p;
    p.x = enemy.x + config.attack_radius * std::cos(angle);
    p.y = enemy.y + config.attack_radius * std::sin(angle);
    const int cost = costAt(grid, p);
    const bool feasible = cost >= 0 && cost <= config.cost_threshold;
    plan.candidates.push_back({p, cost, feasible});
    if (!feasible) continue;

    const double dx = p.x - robot.x;
    const double dy = p.y - robot.y;
    const double distance_squared = dx * dx + dy * dy;
    if (!plan.goal || distance_squared < best_distance_squared) {
      best_distance_squared = distance_squared;
      plan.goal.emplace().position = p;
    }
  }
  if (plan.goal) {
    auto & goal = *plan.goal;
    const double yaw = std::atan2(enemy.y - goal.position.y, enemy.x - goal.position.x);
    goal.orientation.z = std::sin(yaw / 2);
    goal.orientation.w = std::cos(yaw / 2);
  }
  return plan;
}
}  // namespace cod_behavior
