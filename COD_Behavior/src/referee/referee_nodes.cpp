#include "cod_behavior/runtime/nodes.hpp"
#include "cod_behavior/referee/state.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rm_interfaces/msg/serial_command.hpp>
#include <rm_interfaces/msg/serial_receive_data.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace cod_behavior {
namespace {
double serialTimeout(const rclcpp::Node::SharedPtr &node) {
    if (!node->has_parameter("serial_data_timeout_sec")) {
        node->declare_parameter<double>("serial_data_timeout_sec", 1.0);
    }
    return node->get_parameter("serial_data_timeout_sec").as_double();
}

class MapYaw {
public:
    explicit MapYaw(const rclcpp::Node::SharedPtr &node)
        : global_node_(node), tf_buffer_(node->get_clock()), tf_listener_(tf_buffer_, node, false) {}

    std::optional<double> read() {
        constexpr double max_tf_age_sec = 0.5;
        try {
            const auto tf = tf_buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
            const double age = (global_node_->now() - rclcpp::Time(tf.header.stamp)).seconds();
            // 停发后 TF 缓存仍能返回上一帧，只在时间戳有效时更新角度。
            if (std::abs(age) > max_tf_age_sec) {
                return std::nullopt;
            }
            return tf2::getYaw(tf.transform.rotation);
        } catch (const tf2::TransformException &ex) {
            RCLCPP_DEBUG_THROTTLE(global_node_->get_logger(), *global_node_->get_clock(),
                                  2000, "无法读取车身偏航角: %s", ex.what());
            return std::nullopt;
        }
    }

private:
    rclcpp::Node::SharedPtr global_node_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
};

// 缓存串口消息，tick 时将有效数据写入黑板
class WriteToBlackboard : public BT::SyncActionNode {
public:
    WriteToBlackboard(const std::string &name,
                      const BT::NodeConfiguration &config,
                      const std::shared_ptr<rclcpp::Node> &global_node)
        : BT::SyncActionNode(name, config),
          global_node_(global_node),
          yaw_(global_node),
          state_(serialTimeout(global_node)) {
        sub_ = global_node_->create_subscription<rm_interfaces::msg::SerialReceiveData>(
            "/SerialReceiveData", 10,
            [this](rm_interfaces::msg::SerialReceiveData::ConstSharedPtr msg) {
                state_.receive(msg->judge_system_data, RefereeState::Clock::now());
            });
        command_pub_ = global_node_->create_publisher<rm_interfaces::msg::SerialCommand>(
            "/SerialCommand", rclcpp::QoS(1));
    }

    static BT::PortsList providedPorts() {
        return {
            BT::OutputPort<float>("Hp"),
            BT::OutputPort<bool>("Zone_status"),
            BT::OutputPort<bool>("Is_defence"),
            BT::OutputPort<bool>("Is_attack"),
            BT::OutputPort<bool>("Self_status"),
            BT::OutputPort<bool>("Is_recover"),
            BT::OutputPort<bool>("Data_valid"),
            BT::OutputPort<double>("Map_yaw_rad", "base_link 在 map 中的偏航角（弧度）"),
            BT::OutputPort<bool>("Map_yaw_valid", "本次偏航角是否有效"),
            BT::InputPort<bool>("send_enabled", false, "是否发布下位机命令"),
            BT::InputPort<uint8_t>("command1", uint8_t{0}, "下位机命令整数 1，范围 0～255"),
            BT::InputPort<uint8_t>("command2", uint8_t{0}, "下位机命令整数 2，范围 0～255"),
            BT::InputPort<uint8_t>("command3", uint8_t{0}, "下位机命令整数 3，范围 0～255"),
        };
    }

    BT::NodeStatus tick() override {
        const auto yaw = yaw_.read();
        setOutput("Map_yaw_valid", yaw.has_value());
        if (yaw) setOutput("Map_yaw_rad", *yaw);

        // 首个有效接收帧之前也允许发送下位机命令。
        if (!publishCommand()) return BT::NodeStatus::FAILURE;
        const auto data = state_.current(RefereeState::Clock::now());
        setOutput("Data_valid", data.has_value());
        if (!data) return BT::NodeStatus::FAILURE;

        setOutput("Hp", data->hp);
        setOutput("Zone_status", data->zone_status);
        setOutput("Is_defence", data->is_defence);
        setOutput("Is_attack", data->is_attack);
        setOutput("Self_status", data->self_status);
        setOutput("Is_recover", data->is_recover);
        return BT::NodeStatus::SUCCESS;
    }

private:
    rclcpp::Node::SharedPtr global_node_;
    MapYaw yaw_;
    RefereeState state_;
    rclcpp::Subscription<rm_interfaces::msg::SerialReceiveData>::SharedPtr sub_;
    rclcpp::Publisher<rm_interfaces::msg::SerialCommand>::SharedPtr command_pub_;

    bool publishCommand() {
        const auto enabled = getInput<bool>("send_enabled");
        if (!enabled) {
            RCLCPP_ERROR(global_node_->get_logger(), "读取 send_enabled 失败: %s",
                         enabled.error().c_str());
            return false;
        }
        if (!enabled.value()) {
            return true;
        }
        const auto command1 = getInput<uint8_t>("command1");
        const auto command2 = getInput<uint8_t>("command2");
        const auto command3 = getInput<uint8_t>("command3");
        if (!command1 || !command2 || !command3) {
            RCLCPP_ERROR(global_node_->get_logger(), "读取 command1/2/3 输入端口失败，不发布命令");
            return false;
        }
        rm_interfaces::msg::SerialCommand msg;
        msg.command1 = command1.value();
        msg.command2 = command2.value();
        msg.command3 = command3.value();
        command_pub_->publish(msg);
        return true;
    }
};

namespace detail {
template <typename T>
T requiredInput(const BT::TreeNode &node, const std::string &port) {
    auto input = node.getInput<T>(port);
    if (!input) {
        throw BT::RuntimeError("missing input [", port, "]: ", input.error());
    }
    return input.value();
}
}  // namespace detail

// 血量检测
class HpCondition : public BT::ConditionNode {
public:
    HpCondition(const std::string &name, const BT::NodeConfiguration &config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<float>("Hp")};
    }

    BT::NodeStatus tick() override {
        const float hp = cod_behavior::detail::requiredInput<float>(*this, "Hp");
        return needsRecovery(hp) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
};

class ZsCondition : public BT::ConditionNode {
public:
    ZsCondition(const std::string &name, const BT::NodeConfiguration &config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<bool>("Zone_status")};
    }

    BT::NodeStatus tick() override {
        const bool zone_status = cod_behavior::detail::requiredInput<bool>(*this, "Zone_status");
        return zone_status ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
};

class StayHome : public BT::ConditionNode {
public:
    StayHome(const std::string &name, const BT::NodeConfiguration &config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<float>("Hp")};
    }

    BT::NodeStatus tick() override {
        const float hp = cod_behavior::detail::requiredInput<float>(*this, "Hp");
        return recovered(hp) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
    }
};

class ZonePatrolCondition : public BT::ConditionNode {
public:
    ZonePatrolCondition(const std::string &name, const BT::NodeConfiguration &config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<bool>("Zone_status")};
    }

    BT::NodeStatus tick() override {
        const bool zone_status = cod_behavior::detail::requiredInput<bool>(*this, "Zone_status");
        return !zone_status ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
};

}  // namespace

void registerReferee(BT::BehaviorTreeFactory &factory, const rclcpp::Node::SharedPtr &node) {
    factory.registerNodeType<WriteToBlackboard>("WriteToBlackboard", node);
    factory.registerNodeType<HpCondition>("HpCondition");
    factory.registerNodeType<ZsCondition>("ZsCondition");
    factory.registerNodeType<StayHome>("StayHome");
    factory.registerNodeType<ZonePatrolCondition>("ZonePatrolCondition");
}
}  // namespace cod_behavior
