#pragma once

#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace cod_behavior {

// 默认统计 CameraInfo 到达频率。rviz_marker 模式将车身坐标转换到地图坐标系。
class VisionCommunicationTest {
public:
    explicit VisionCommunicationTest(rclcpp::Node &node)
        : logger_(node.get_logger()), clock_(node.get_clock()) {
        if (node.declare_parameter<bool>("rviz_marker", false)) {
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(clock_);
            tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, &node);
            map_publisher_ = node.create_publisher<PointStamped>("~/map_point", 1);
            marker_subscription_ = node.create_subscription<Marker>(
                "vision_test_publisher/base_link_marker", 1,
                [this](Marker::ConstSharedPtr msg) { transformMarker(*msg); });
            RCLCPP_INFO(logger_, "接收 %s，转换后的地图坐标发布到 %s",
                        marker_subscription_->get_topic_name(), map_publisher_->get_topic_name());
            return;
        }

        subscription_ = node.create_subscription<sensor_msgs::msg::CameraInfo>(
            "camera/camera_info", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr) {
                last_received_ = Clock::now();
                ++received_;
            });
        timer_ = node.create_wall_timer(std::chrono::seconds(1), [this]() { report(); });
        RCLCPP_INFO(logger_, "等待 CameraInfo 消息，话题 %s", subscription_->get_topic_name());
    }

    VisionCommunicationTest(const VisionCommunicationTest &) = delete;
    VisionCommunicationTest &operator=(const VisionCommunicationTest &) = delete;

private:
    using Clock = std::chrono::steady_clock;
    using Marker = visualization_msgs::msg::Marker;
    using PointStamped = geometry_msgs::msg::PointStamped;

    void transformMarker(const Marker &marker) {
        if (marker.action != Marker::ADD) {
            return;
        }
        const auto &p = marker.pose.position;
        if (marker.header.frame_id != "base_link" ||
            !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "忽略坐标系或位置无效的 Marker");
            return;
        }

        // 保留测量时刻，让 TF 根据当时的车身位姿处理平移和旋转。
        PointStamped base_point;
        base_point.header = marker.header;
        base_point.point = p;
        try {
            const auto map_point = tf_buffer_->transform(
                base_point, "map", tf2::durationFromSec(0.05));
            map_publisher_->publish(map_point);
            const auto &q = map_point.point;
            RCLCPP_INFO_THROTTLE(
                logger_, *clock_, 1000,
                "base_link (%.2f, %.2f, %.2f)  ->  map (%.2f, %.2f, %.2f) m",
                p.x, p.y, p.z, q.x, q.y, q.z);
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
                                 "本帧 base_link 转 map 失败，跳过该点: %s", ex.what());
        }
    }

    void report() {
        const auto now = Clock::now();
        const double elapsed = std::chrono::duration<double>(now - last_report_).count();
        const auto count = received_ - previous_count_;
        last_report_ = now;
        previous_count_ = received_;

        if (received_ == 0) {
            return;
        }
        if (now - last_received_ >= std::chrono::seconds(2)) {
            if (!timed_out_) {
                RCLCPP_WARN(logger_, "已连续 2 秒未收到 CameraInfo 消息");
                timed_out_ = true;
            }
            return;
        }
        if (timed_out_) {
            RCLCPP_INFO(logger_, "CameraInfo 消息已恢复");
            timed_out_ = false;
        }

        const double hz = static_cast<double>(count) / elapsed;
        RCLCPP_INFO(logger_, "CameraInfo 接收频率 %.1f Hz，累计 %zu 条", hz, received_);
    }

    rclcpp::Logger logger_;
    rclcpp::Clock::SharedPtr clock_;
    Clock::time_point last_report_ = Clock::now();
    Clock::time_point last_received_{};
    std::size_t received_ = 0;
    std::size_t previous_count_ = 0;
    bool timed_out_ = false;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<PointStamped>::SharedPtr map_publisher_;
    rclcpp::Subscription<Marker>::SharedPtr marker_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cod_behavior
