#pragma once

#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace cod_behavior {

// 默认模拟未标定相机。独立的 RViz 模式只绘制一个固定标记。
class VisionTestPublisher {
public:
    explicit VisionTestPublisher(rclcpp::Node &node) {
        if (node.declare_parameter<bool>("rviz_marker", false)) {
            startMarkerDemo(node);
            return;
        }

        auto publisher = node.create_publisher<sensor_msgs::msg::CameraInfo>(
            "camera/camera_info", rclcpp::SensorDataQoS());

        // 定时器持有发布器和时钟，每 50 ms 发布一条带新时间戳的消息。
        timer_ = node.create_wall_timer(
            std::chrono::milliseconds(50), [publisher, clock = node.get_clock()] {
                sensor_msgs::msg::CameraInfo msg;
                msg.header.stamp = clock->now();
                msg.header.frame_id = "mock_camera_optical_frame";
                msg.width = 640;
                msg.height = 480;
                publisher->publish(msg);
            });

        RCLCPP_INFO(node.get_logger(), "开始持续发布模拟 CameraInfo，话题 %s，频率 20 Hz",
                    publisher->get_topic_name());
    }

private:
    void startMarkerDemo(rclcpp::Node &node) {
        using Marker = visualization_msgs::msg::Marker;
        auto publisher = node.create_publisher<Marker>("~/base_link_marker", 1);

        Marker marker;
        marker.header.frame_id = "base_link";
        marker.ns = "frame_demo";
        marker.id = 0;
        marker.type = Marker::SPHERE;
        marker.action = Marker::ADD;
        marker.frame_locked = true;
        marker.lifetime.sec = 1;

        // 以车身为参照，沿 X 轴两格，沿 Y 轴一格。每格 0.25 m。
        marker.pose.position.x = 0.5;
        marker.pose.position.y = 0.25;
        marker.pose.position.z = 0.0;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.08;
        marker.color.r = 1.0F;
        marker.color.g = 0.8F;
        marker.color.a = 1.0F;

        timer_ = node.create_wall_timer(
            std::chrono::milliseconds(50), [publisher, clock = node.get_clock(), marker] {
                auto msg = marker;
                msg.header.stamp = clock->now();
                publisher->publish(msg);
            });
        RCLCPP_INFO(node.get_logger(), "持续发布 RViz 固定标记，话题 %s", publisher->get_topic_name());
    }

    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cod_behavior
