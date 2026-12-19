#include "cod_behavior/patrol/route.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>

namespace cod_behavior {
std::vector<Waypoint> readRoute(std::istream &input, const std::string &frame_id,
                                WaypointFormat format) {
    std::vector<Waypoint> route;
    std::string line;
    // 跳过 CSV 表头
    std::getline(input, line);

    while (std::getline(input, line)) {
        if (line.empty()) continue;

        std::istringstream ss(line);
        std::string token;
        std::vector<std::string> tokens;

        while (std::getline(ss, token, ',')) {
            tokens.push_back(token);
        }

        // 至少需要 8 列: id, pose_x, pose_y, pose_z, rot_x, rot_y, rot_z, rot_w
        if (tokens.size() < 8) {
            continue;
        }

        try {
            geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = frame_id;

            pose.pose.position.x = std::stod(tokens[1]);
            pose.pose.position.y = std::stod(tokens[2]);
            pose.pose.position.z = std::stod(tokens[3]);

            pose.pose.orientation.x = std::stod(tokens[4]);
            pose.pose.orientation.y = std::stod(tokens[5]);
            pose.pose.orientation.z = std::stod(tokens[6]);
            pose.pose.orientation.w = std::stod(tokens[7]);

            // 第 10 列（index 9）为 wait_sec，缺省为 0。
            double wt = 0.0;
            if (format == WaypointFormat::Patrol && tokens.size() > 9 && !tokens[9].empty()) {
                wt = std::stod(tokens[9]);
                if (!std::isfinite(wt) || wt < 0.0) {
                    continue;
                }
            }
            route.push_back({pose, wt});
        } catch (const std::invalid_argument &) {
            continue;
        } catch (const std::out_of_range &) {
            continue;
        }
    }
    return route;
}

std::optional<int> nextWaypointIndex(int index, int count) {
    if (index < 0 || index >= count) return std::nullopt;
    return (index + 1) % count;
}
}  // namespace cod_behavior
