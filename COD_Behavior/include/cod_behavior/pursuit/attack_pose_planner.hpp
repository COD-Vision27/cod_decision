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

#pragma once

#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <optional>
#include <vector>

namespace cod_behavior
{
struct AttackPoseConfig
{
  double attack_radius = 0.5;
  int num_sectors = 36;
  int cost_threshold = 50;
  void validate() const;
};

struct AttackCandidate
{
  geometry_msgs::msg::Point position;
  int cost;
  bool feasible;
};

struct AttackPlan
{
  std::optional<geometry_msgs::msg::Pose> goal;
  std::vector<AttackCandidate> candidates;
};

// 输入坐标均在轴对齐栅格的坐标系中。没有可用目标时仍返回采样结果供显示。
AttackPlan calculateAttackPose(
  const geometry_msgs::msg::Point & enemy, const geometry_msgs::msg::Point & robot,
  const nav_msgs::msg::OccupancyGrid & grid, const AttackPoseConfig & config);
}  // namespace cod_behavior
