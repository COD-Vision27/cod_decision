#include "cod_behavior/runtime/nodes.hpp"
#include "cod_behavior/patrol/route.hpp"

#include <behaviortree_ros2/bt_action_node.hpp>
#include <behaviortree_ros2/bt_topic_pub_node.hpp>
#include <nav2_msgs/action/follow_waypoints.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <cmath>
#include <fstream>
#include <sstream>

namespace cod_behavior {
namespace {
bool loadNavigationGoals(const BT::TreeNode &node,
                         std::vector<geometry_msgs::msg::PoseStamped> &poses) {
    auto file = node.getInput<std::string>("waypoint_file");
    if (!file) {
        RCLCPP_ERROR(rclcpp::get_logger("Navigation"), "%s", file.error().c_str());
        return false;
    }
    auto frame = node.getInput<std::string>("frame_id");
    std::ifstream stream(file.value());
    auto route = readRoute(stream, frame && !frame.value().empty() ? frame.value() : "map",
                           WaypointFormat::PosesOnly);
    if (route.empty()) {
        RCLCPP_ERROR(rclcpp::get_logger("Navigation"), "无法加载航点: %s", file.value().c_str());
        return false;
    }
    const auto now = rclcpp::Clock().now();
    poses.clear();
    poses.reserve(route.size());
    for (auto &waypoint : route) {
        waypoint.pose.header.stamp = now;
        poses.push_back(std::move(waypoint.pose));
    }
    return true;
}

/**
 * @brief 通过话题发布 Nav2 目标点的行为树节点
 *
 * 该节点通过发布 geometry_msgs::msg::PoseStamped 消息到指定话题来设置导航目标。
 * 默认话题为 /goal_pose，这是 Nav2 的标准目标点输入话题。
 */
class PubNav2Goal : public BT::RosTopicPubNode<geometry_msgs::msg::PoseStamped> {
public:
    // 构造函数
    PubNav2Goal(
        const std::string &name,
        const BT::NodeConfiguration &conf,
        const BT::RosNodeParams &params)
        : RosTopicPubNode<geometry_msgs::msg::PoseStamped>(name, conf, params)
    {
    }

    // 定义节点需要的输入端口
    static BT::PortsList providedPorts() {
        return providedBasicPorts({
            BT::InputPort<geometry_msgs::msg::PoseStamped>("goal_pose", "导航目标位置"),
            BT::InputPort<bool>("pursuit", false, "本次发布是否为追击目标"),
            BT::InputPort<std::string>("frame_id", "map", "坐标系ID,默认为map")
        });
    }

    // 设置要发布的消息
    bool setMessage(geometry_msgs::msg::PoseStamped &msg) override {
        // 从输入端口获取目标位置
        auto res = getInput<geometry_msgs::msg::PoseStamped>("goal_pose");
        if (!res) {
            RCLCPP_ERROR(node_->get_logger(), "读取端口[goal_pose]时出错: %s", res.error().c_str());
            return false;
        }

        msg = res.value();

        // 设置frame_id（如果未设置则使用输入端口的值）
        if (msg.header.frame_id.empty()) {
            auto frame_res = getInput<std::string>("frame_id");
            msg.header.frame_id = (frame_res && !frame_res.value().empty()) ? frame_res.value() : "map";
        }

        // 原地接管使用车身原点和最新 TF，避免请求尚未到达的变换。
        if (msg.header.frame_id == "map") {
            msg.header.stamp = node_->now();
        }
        config().blackboard->set("pursuit_active", getInput<bool>("pursuit").value());

        // 输出调试信息
        RCLCPP_INFO(node_->get_logger(),
            "PubNav2Goal: 发布目标点 [%.2f, %.2f, %.2f] frame: %s",
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
            msg.header.frame_id.c_str());

        return true;
    }
};

// 多点导航行为树节点：从 CSV 文件加载航点，通过 Nav2 的 follow_waypoints action 下发
class FollowWaypointsAction : public BT::RosActionNode<nav2_msgs::action::FollowWaypoints> {
public:
    FollowWaypointsAction(
        const std::string &name,
        const BT::NodeConfiguration &conf,
        const BT::RosNodeParams &params)
        : RosActionNode<nav2_msgs::action::FollowWaypoints>(name, conf, params)
    {
    }

    static BT::PortsList providedPorts() {
        return providedBasicPorts({
            BT::InputPort<std::string>("waypoint_file", "航点 CSV 文件的绝对路径"),
            BT::InputPort<std::string>("frame_id", "map", "坐标系 ID,默认为 map"),
            BT::OutputPort<int>("current_waypoint", "当前正在前往的航点索引"),
        });
    }

    bool setGoal(Goal &goal) override {
        if (!loadNavigationGoals(*this, goal.poses)) return false;
        const auto &waypoints = goal.poses;
        RCLCPP_INFO(logger(), "FollowWaypointsAction: 已加载 %lu 个航点，准备下发", static_cast<unsigned long>(waypoints.size()));
        for (size_t i = 0; i < waypoints.size(); ++i) {
            RCLCPP_INFO(logger(), "  航点[%lu]: [%.2f, %.2f]",
                        static_cast<unsigned long>(i), waypoints[i].pose.position.x, waypoints[i].pose.position.y);
        }
        return true;
    }

    void onHalt() override {
        RCLCPP_WARN(logger(), "FollowWaypointsAction: 多点导航已被中断");
    }

    BT::NodeStatus onResultReceived(const WrappedResult &wr) override {
        RCLCPP_INFO(logger(), "FollowWaypointsAction: 所有航点导航完成!");
        if (wr.result && !wr.result->missed_waypoints.empty()) {
            {
                std::ostringstream oss;
                oss << "  有 " << wr.result->missed_waypoints.size() << " 个航点未到达:";
                std::string msg = oss.str();
                RCLCPP_WARN(logger(), "%s", msg.c_str());
            }

            // 存在未到达的航点时返回失败
            return BT::NodeStatus::FAILURE;
        }

        /*
         * 此处未检查 wr.code，以下两种情况都会返回成功
         * - wr.result 为空指针
         * - wr.result 有值且 missed_waypoints 为空
         */
        RCLCPP_INFO(logger(), "  所有航点均已成功到达");
        return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus onFeedback(
        const std::shared_ptr<const nav2_msgs::action::FollowWaypoints::Feedback> feedback) override {
        // 将反馈日志降为 DEBUG，避免频繁 INFO 污染日志
        RCLCPP_DEBUG(logger(), "FollowWaypointsAction: 正在前往航点 %u", static_cast<unsigned>(feedback->current_waypoint));
        // 将当前航点索引写回黑板
        setOutput("current_waypoint", static_cast<int>(feedback->current_waypoint));
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override {
        RCLCPP_ERROR_STREAM(logger(), "FollowWaypointsAction 失败，错误码: " << BT::toStr(error));
        return BT::NodeStatus::FAILURE;
    }
};

// 穿越导航行为树节点：从 CSV 加载航点，通过 Nav2 的 navigate_through_poses action
// 规划一条平滑路径穿越所有航点，不在中间航点停留，适合巡逻/快速穿越场景
class NavigateThroughPosesAction : public BT::RosActionNode<nav2_msgs::action::NavigateThroughPoses> {
public:
    NavigateThroughPosesAction(
        const std::string &name,
        const BT::NodeConfiguration &conf,
        const BT::RosNodeParams &params)
        : RosActionNode<nav2_msgs::action::NavigateThroughPoses>(name, conf, params),
          total_waypoints_(0)
    {
    }

    static BT::PortsList providedPorts() {
        return providedBasicPorts({
            BT::InputPort<std::string>("waypoint_file", "航点 CSV 文件的绝对路径"),
            BT::InputPort<std::string>("frame_id", "map", "坐标系 ID,默认为 map"),
            BT::OutputPort<int>("current_waypoint", "当前正在前往的航点索引"),
        });
    }

    bool setGoal(Goal &goal) override {
        if (!loadNavigationGoals(*this, goal.poses)) return false;
        const auto &waypoints = goal.poses;
        total_waypoints_ = static_cast<int>(waypoints.size());

        RCLCPP_INFO(logger(), "NavigateThroughPosesAction: 已加载 %d 个航点，准备穿越导航", total_waypoints_);
        for (size_t i = 0; i < waypoints.size(); ++i) {
            RCLCPP_INFO(logger(), "  航点[%zu]: [%.2f, %.2f]",
                        i, waypoints[i].pose.position.x, waypoints[i].pose.position.y);
        }
        return true;
    }

    void onHalt() override {
        RCLCPP_WARN(logger(), "NavigateThroughPosesAction: 穿越导航已被中断");
    }

    BT::NodeStatus onResultReceived(const WrappedResult &wr) override {
        RCLCPP_INFO(logger(), "NavigateThroughPosesAction: 穿越导航完成!");
        if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_WARN(logger(), "  穿越导航未成功，结果码: %d", static_cast<int>(wr.code));
            return BT::NodeStatus::FAILURE;
        }
        RCLCPP_INFO(logger(), "  所有航点均已成功穿越");
        return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus onFeedback(
        const std::shared_ptr<const nav2_msgs::action::NavigateThroughPoses::Feedback> feedback) override {
        int remaining = feedback->number_of_poses_remaining;
        int current = total_waypoints_ - remaining;
        RCLCPP_DEBUG(logger(), "NavigateThroughPosesAction: 正在前往航点 %d/%d",
                     current, total_waypoints_);
        setOutput("current_waypoint", current);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override {
        RCLCPP_ERROR_STREAM(logger(), "NavigateThroughPosesAction 失败，错误码: " << BT::toStr(error));
        return BT::NodeStatus::FAILURE;
    }

private:
    int total_waypoints_;
};

// 通过 TF2 查询机器人位姿，判断是否到达目标点
class WaitUntilReached : public BT::StatefulActionNode {
public:
    WaitUntilReached(const std::string &name,
                     const BT::NodeConfiguration &config,
                     const std::shared_ptr<rclcpp::Node> &node)
        : BT::StatefulActionNode(name, config), node_(node)
    {
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_);
    }

    static BT::PortsList providedPorts() {
        return {
            BT::InputPort<geometry_msgs::msg::PoseStamped>("goal_pose", "目标位姿"),
            BT::InputPort<double>("tolerance", 0.5, "到达判定距离阈值 (m)"),
        };
    }

    BT::NodeStatus onStart() override {
        auto goal_res = getInput<geometry_msgs::msg::PoseStamped>("goal_pose");
        auto tol_res = getInput<double>("tolerance");

        if (!goal_res) {
            RCLCPP_ERROR(node_->get_logger(), "WaitUntilReached: 读取 goal_pose 失败");
            return BT::NodeStatus::FAILURE;
        }

        goal_ = goal_res.value();
        tolerance_ = (tol_res) ? tol_res.value() : 0.5;

        RCLCPP_INFO(node_->get_logger(),
                    "WaitUntilReached: 等待到达 [%.2f, %.2f], 阈值=%.2f",
                    goal_.pose.position.x, goal_.pose.position.y, tolerance_);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        geometry_msgs::msg::TransformStamped transform;
        try {
            transform = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                 "WaitUntilReached: TF 查询失败: %s", ex.what());
            return BT::NodeStatus::RUNNING;
        }

        double dx = transform.transform.translation.x - goal_.pose.position.x;
        double dy = transform.transform.translation.y - goal_.pose.position.y;
        double distance = std::sqrt(dx * dx + dy * dy);

        if (distance < tolerance_) {
            RCLCPP_INFO(node_->get_logger(),
                        "WaitUntilReached: 已到达目标点 (距离=%.2f)", distance);
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        RCLCPP_WARN(node_->get_logger(), "WaitUntilReached: 被中断");
    }

private:
    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    geometry_msgs::msg::PoseStamped goal_;
    double tolerance_ = 0.5;
};

}  // namespace

void registerNavigation(BT::BehaviorTreeFactory &factory, const rclcpp::Node::SharedPtr &node) {
    auto actionParams = [&](const std::string &topic) {
        BT::RosNodeParams params(node, topic);
        params.server_timeout = std::chrono::seconds(5);
        params.wait_for_server_timeout = std::chrono::seconds(10);
        return params;
    };
    factory.registerNodeType<FollowWaypointsAction>(
        "FollowWaypointsAction", actionParams("/follow_waypoints"));
    factory.registerNodeType<NavigateThroughPosesAction>(
        "NavigateThroughPosesAction", actionParams("/navigate_through_poses"));
    factory.registerNodeType<PubNav2Goal>("PubNav2Goal", BT::RosNodeParams(node, "/goal_pose"));
    factory.registerNodeType<WaitUntilReached>("WaitUntilReached", node);
}
}  // namespace cod_behavior
