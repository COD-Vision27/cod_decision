#include "cod_behavior/runtime/blackboard.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <filesystem>
#include <limits>

namespace cod_behavior {
namespace {
namespace fs = std::filesystem;

std::string resourcePath(const std::string &value) {
    fs::path path(value);
    if (path.is_absolute() || path.empty()) return value;
    return (fs::path(ament_index_cpp::get_package_share_directory("cod_behavior")) / path).string();
}

// 按参数前缀读取目标位姿
geometry_msgs::msg::PoseStamped loadPoseStamped(
    const rclcpp::Node::SharedPtr &node,
    const std::string &prefix) {
    geometry_msgs::msg::PoseStamped pose;

    pose.header.frame_id =
        node->get_parameter(prefix + ".frame_id").as_string();
    pose.pose.position.x =
        node->get_parameter(prefix + ".position.x").as_double();
    pose.pose.position.y =
        node->get_parameter(prefix + ".position.y").as_double();
    pose.pose.position.z =
        node->get_parameter(prefix + ".position.z").as_double();
    pose.pose.orientation.w =
        node->get_parameter(prefix + ".orientation.w").as_double();
    return pose;
}

}  // namespace

std::string treePath(const rclcpp::Node::SharedPtr &node) {
    fs::path path(node->get_parameter("cod_bt_path").as_string());
    // 保留外部自定义树以及旧版 YAML 中的源码路径。
    if (path.empty()) throw std::invalid_argument("cod_bt_path 不能为空");
    if (path.is_absolute()) return path.string();
    if (*path.begin() != "trees" && fs::exists(path)) return path.string();
    path = path.lexically_normal();
    if (*path.begin() == "COD_Behavior") path = path.lexically_relative("COD_Behavior");
    if (*path.begin() == "cod_bt") {
        auto relative = path.lexically_relative("cod_bt");
        auto active = resourcePath("trees/" + relative.string());
        if (fs::exists(active)) return active;
        return resourcePath("trees/examples/" + relative.string());
    }
    return resourcePath(path.string());
}

BT::Blackboard::Ptr createBlackboard(const rclcpp::Node::SharedPtr &node) {
    auto blackboard = BT::Blackboard::create();

    // 初始化黑板数据
    auto maingoal = loadPoseStamped(node, "nav_pose.main");
    auto homegoal = loadPoseStamped(node, "nav_pose.home");

    blackboard->set<geometry_msgs::msg::PoseStamped>("main_position", maingoal);
    blackboard->set<geometry_msgs::msg::PoseStamped>("home_position", homegoal);

    // 串口失效或无巡逻点接管时，仅替换本树刚发布的追击目标。
    geometry_msgs::msg::PoseStamped hold_pose;
    hold_pose.header.frame_id = node->get_parameter_or<std::string>(
        "CalculateAttackPose.robot_base_frame", "base_link");
    hold_pose.pose.orientation.w = 1.0;
    blackboard->set("hold_pose", hold_pose);
    blackboard->set<bool>("pursuit_active", false);

    blackboard->set<float>("hp", 400.0);
    blackboard->set<bool>("zone_status", false);
    blackboard->set<bool>("self_status", false);
    blackboard->set<bool>("is_recover", false);
    blackboard->set<bool>("is_defence", false);
    blackboard->set<bool>("is_attack", false);
    blackboard->set<int>("wp_idx", 0);
    blackboard->set<double>("wait_sec", 0.0);
    blackboard->set<bool>("serial_data_valid", false);
    blackboard->set<double>("map_yaw_rad", 0.0);
    blackboard->set<bool>("map_yaw_valid", false);

    // ROS 参数只用于启动时初始化；运行中行为树可以继续修改这些黑板键。
    if (!node->has_parameter("serial_send_enabled")) {
        node->declare_parameter<bool>("serial_send_enabled", false);
    }
    blackboard->set<bool>(
        "serial_send_enabled",
        node->get_parameter("serial_send_enabled").as_bool());
    for (const char *key : {"serial_command1", "serial_command2", "serial_command3"}) {
        if (!node->has_parameter(key)) {
            node->declare_parameter<int64_t>(key, 0);
        }
        const int64_t value = node->get_parameter(key).as_int();
        if (value < 0 || value > std::numeric_limits<uint8_t>::max()) {
            throw std::invalid_argument(std::string(key) + " 超出 uint8 范围（0～255）");
        }
        blackboard->set<uint8_t>(key, static_cast<uint8_t>(value));
    }

    for (const auto &name : {"patrol", "preload_patrol", "rmul26"}) {
        const std::string key = std::string(name) + "_file";
        const auto fallback = std::string("config/waypoints/") + name + ".csv";
        blackboard->set(key, resourcePath(node->get_parameter_or<std::string>(key, fallback)));
    }
    return blackboard;
}
}  // namespace cod_behavior
