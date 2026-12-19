#include "vision_communication_test.hpp"

#include <memory>

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("vision_communication_test");
    // 订阅和定时器由 monitor 持有，整个 spin 期间都要保持它存活。
    [[maybe_unused]] cod_behavior::VisionCommunicationTest monitor{*node};
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
