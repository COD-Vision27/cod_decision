#include "vision_test_publisher.hpp"

#include <memory>

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("vision_test_publisher");
    [[maybe_unused]] cod_behavior::VisionTestPublisher publisher{*node};
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
