#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <thread>
#include <rm_interfaces/msg/serial_receive_data.hpp>
#include <rclcpp/rclcpp.hpp>

class SerialTestPublisher : public rclcpp::Node {
public:
    SerialTestPublisher(float hp, bool zone_status)
        : Node("sendmsg"), hp_(hp), zone_status_(zone_status) {
        publisher_ = this->create_publisher<rm_interfaces::msg::SerialReceiveData>(
            "SerialReceiveData", 10);
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&SerialTestPublisher::timer_callback, this));
    }

private:
    void timer_callback() {
        rm_interfaces::msg::SerialReceiveData msg;
        auto &data = msg.judge_system_data;
        data.hp = hp_;
        data.zone_status = zone_status_;
        data.is_defence = false;
        data.is_attack = false;

        RCLCPP_INFO(this->get_logger(),
                    "使用hp = %.1f      zone_status = %s      is_defence = false         is_attack = false\n",
                    static_cast<double>(data.hp), data.zone_status ? "true" : "false");
        publisher_->publish(msg);
    }

    const float hp_;
    const bool zone_status_;
    rclcpp::Publisher<rm_interfaces::msg::SerialReceiveData>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

inline int runSerialTest(int argc, char **argv, float hp, bool zone_status) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SerialTestPublisher>(hp, zone_status);
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    rclcpp::shutdown();
    return 0;
}
