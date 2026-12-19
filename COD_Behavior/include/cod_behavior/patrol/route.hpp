#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <istream>
#include <optional>
#include <string>
#include <vector>

namespace cod_behavior {
struct Waypoint {
    geometry_msgs::msg::PoseStamped pose;
    double wait_sec = 0.0;
};

// Nav2 的多点 Action 只读取位姿，忽略等待列。
enum class WaypointFormat { Patrol, PosesOnly };
std::vector<Waypoint> readRoute(std::istream &input, const std::string &frame,
                                WaypointFormat format = WaypointFormat::Patrol);
std::optional<int> nextWaypointIndex(int index, int count);
}  // namespace cod_behavior
