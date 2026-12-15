#pragma once
#include <behaviortree_cpp/condition_node.h>
#include <behaviortree_cpp/exceptions.h>
#include <string>

namespace cod_behavior::detail {
template <typename T>
T requiredInput(const BT::TreeNode &node, const std::string &port) {
    auto input = node.getInput<T>(port);
    if (!input) {
        throw BT::RuntimeError("missing input [", port, "]: ", input.error());
    }
    return input.value();
}
}  // namespace cod_behavior::detail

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
        return hp < 210 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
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
        return hp >= 350 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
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
