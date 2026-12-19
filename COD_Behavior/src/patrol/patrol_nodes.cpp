#include "cod_behavior/runtime/nodes.hpp"
#include "cod_behavior/patrol/route.hpp"

#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <fstream>

namespace cod_behavior {
namespace {
// 从 CSV 加载航点列表到黑板
class LoadWaypoints : public BT::SyncActionNode {
public:
    LoadWaypoints(const std::string &name, const BT::NodeConfiguration &config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {
            BT::InputPort<std::string>("waypoint_file", "航点 CSV 文件的绝对路径"),
            BT::InputPort<std::string>("frame_id", "map", "坐标系 ID"),
            BT::OutputPort<std::vector<geometry_msgs::msg::PoseStamped>>("waypoints", "航点列表"),
            BT::OutputPort<std::vector<double>>("wait_times", "每个航点的等待时间 (秒)"),
            BT::OutputPort<int>("total_waypoints", "航点总数"),
            BT::OutputPort<int>("wp_idx", "当前航点索引"),

        };
    }

    BT::NodeStatus tick() override {
        auto file_res = getInput<std::string>("waypoint_file");
        if (!file_res) {
            RCLCPP_ERROR(rclcpp::get_logger("LoadWaypoints"),
                         "读取端口 [waypoint_file] 时出错: %s", file_res.error().c_str());
            return BT::NodeStatus::FAILURE;
        }

        auto frame_res = getInput<std::string>("frame_id");
        const std::string frame_id = (frame_res && !frame_res.value().empty()) ? frame_res.value() : "map";

        std::ifstream stream(file_res.value());
        auto route = readRoute(stream, frame_id);
        if (route.empty()) {
            RCLCPP_ERROR(rclcpp::get_logger("LoadWaypoints"),
                         "无法从文件加载航点: %s", file_res.value().c_str());
            return BT::NodeStatus::FAILURE;
        }

        // 仅在写入原有 BT 端口时将位姿和等待时间拆开。
        std::vector<geometry_msgs::msg::PoseStamped> waypoints;
        std::vector<double> wait_times;
        waypoints.reserve(route.size());
        wait_times.reserve(route.size());
        for (auto &wp : route) {
            waypoints.push_back(std::move(wp.pose));
            wait_times.push_back(wp.wait_sec);
        }
        RCLCPP_INFO(rclcpp::get_logger("LoadWaypoints"),
                    "已加载 %lu 个航点", static_cast<unsigned long>(waypoints.size()));

        setOutput("waypoints", waypoints);
        setOutput("wait_times", wait_times);
        setOutput("total_waypoints", static_cast<int>(waypoints.size()));
        setOutput("wp_idx", 0);
        return BT::NodeStatus::SUCCESS;
    }
};

// 根据 wp_idx 从航点列表中取出当前目标点
class GetCurrentWaypoint : public BT::SyncActionNode {
public:
    GetCurrentWaypoint(const std::string &name, const BT::NodeConfiguration &config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {
            BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("waypoints", "航点列表"),
            BT::InputPort<std::vector<double>>("wait_times", "每个航点的等待时间列表"),
            BT::InputPort<int>("wp_idx", "当前航点索引"),
            BT::OutputPort<geometry_msgs::msg::PoseStamped>("current_goal", "当前目标点"),
            BT::OutputPort<double>("current_wait_sec", "当前航点的等待时间"),
        };
    }

    BT::NodeStatus tick() override {
        auto wp_res = getInput<std::vector<geometry_msgs::msg::PoseStamped>>("waypoints");
        auto wt_res = getInput<std::vector<double>>("wait_times");
        auto idx_res = getInput<int>("wp_idx");

        if (!wp_res || !idx_res) {
            RCLCPP_ERROR(rclcpp::get_logger("GetCurrentWaypoint"), "读取端口失败");
            return BT::NodeStatus::FAILURE;
        }

        const auto &waypoints = wp_res.value();
        int idx = idx_res.value();

        if (waypoints.empty() || idx < 0 || idx >= static_cast<int>(waypoints.size())) {
            RCLCPP_ERROR(rclcpp::get_logger("GetCurrentWaypoint"),
                         "航点索引越界: idx=%d, size=%lu", idx,
                         static_cast<unsigned long>(waypoints.size()));
            return BT::NodeStatus::FAILURE;
        }

        auto goal = waypoints[idx];
        goal.header.stamp = rclcpp::Clock().now();

        double wait_sec = 0.0;
        if (wt_res && idx < static_cast<int>(wt_res.value().size())) {
            wait_sec = wt_res.value()[idx];
        }

        RCLCPP_INFO(rclcpp::get_logger("GetCurrentWaypoint"),
                    "当前目标航点[%d]: [%.2f, %.2f], 等待 %.1fs", idx,
                    goal.pose.position.x, goal.pose.position.y, wait_sec);

        setOutput("current_goal", goal);
        setOutput("current_wait_sec", wait_sec);
        return BT::NodeStatus::SUCCESS;
    }
};

// 到达航点后等待指定时间
class WaitDuration : public BT::StatefulActionNode {
public:
    WaitDuration(const std::string &name, const BT::NodeConfiguration &config)
        : BT::StatefulActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {
            BT::InputPort<double>("duration_sec", 5.0, "等待时长 (秒),0 则跳过"),
        };
    }

    BT::NodeStatus onStart() override {
        auto dur_res = getInput<double>("duration_sec");
        duration_ = (dur_res) ? dur_res.value() : 0.0;

        if (duration_ <= 0.0) {
            return BT::NodeStatus::SUCCESS;
        }

        start_time_ = std::chrono::steady_clock::now();
        RCLCPP_INFO(rclcpp::get_logger("WaitDuration"),
                    "在航点等待 %.1f 秒", duration_);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        auto elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start_time_).count();

        if (elapsed >= duration_) {
            RCLCPP_INFO(rclcpp::get_logger("WaitDuration"), "等待完成");
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        RCLCPP_WARN(rclcpp::get_logger("WaitDuration"), "等待被中断");
    }

private:
    double duration_ = 0.0;
    std::chrono::steady_clock::time_point start_time_;
};

// 切换到下一个航点（循环）
class NextWaypoint : public BT::SyncActionNode {
public:
    NextWaypoint(const std::string &name, const BT::NodeConfiguration &config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {
            BT::BidirectionalPort<int>("wp_idx", "当前航点索引"),
            BT::InputPort<int>("total_waypoints", "航点总数"),
        };
    }

    BT::NodeStatus tick() override {
        auto idx_res = getInput<int>("wp_idx");
        auto total_res = getInput<int>("total_waypoints");

        if (!idx_res || !total_res) {
            RCLCPP_ERROR(rclcpp::get_logger("NextWaypoint"), "读取端口失败");
            return BT::NodeStatus::FAILURE;
        }

        int idx = idx_res.value();
        int total = total_res.value();
        auto next = nextWaypointIndex(idx, total);
        if (!next) return BT::NodeStatus::FAILURE;

        RCLCPP_INFO(rclcpp::get_logger("NextWaypoint"),
                    "航点切换: %d -> %d (共 %d 个)", idx, *next, total);

        setOutput("wp_idx", *next);
        return BT::NodeStatus::SUCCESS;
    }
};
}  // namespace

void registerPatrol(BT::BehaviorTreeFactory &factory) {
    factory.registerNodeType<LoadWaypoints>("LoadWaypoints");
    factory.registerNodeType<GetCurrentWaypoint>("GetCurrentWaypoint");
    factory.registerNodeType<NextWaypoint>("NextWaypoint");
    factory.registerNodeType<WaitDuration>("WaitDuration");
}
}  // namespace cod_behavior
