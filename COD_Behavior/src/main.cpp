#include "cod_behavior/runtime/blackboard.hpp"
#include "cod_behavior/runtime/nodes.hpp"

#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <thread>

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::NodeOptions options;
        options.automatically_declare_parameters_from_overrides(true);
        auto node = std::make_shared<rclcpp::Node>("cod_behavior", options);
        BT::BehaviorTreeFactory factory;
        cod_behavior::registerNavigation(factory, node);
        cod_behavior::registerPatrol(factory);
        cod_behavior::registerReferee(factory, node);
        cod_behavior::registerPursuit(factory, node);

        auto tree = factory.createTreeFromFile(
            cod_behavior::treePath(node), cod_behavior::createBlackboard(node));
        BT::Groot2Publisher publisher(tree, 5555);

        // 订阅回调与 tick 依次执行，共享的裁判状态和地图缓存依赖这一顺序。
        while (rclcpp::ok()) {
            rclcpp::spin_some(node);
            tree.tickOnce();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("cod_behavior"), "加载或执行行为树时出错: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
