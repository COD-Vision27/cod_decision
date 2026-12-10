#include "uart_transporter.hpp"
#include "serial_command_protocol.hpp"
#include <rm_interfaces/msg/serial_command.hpp>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <Eigen/Eigen>
#include "colortxt/color_txt.hpp"
#include "iostream"
#include "iomanip"
#include <vector>
#include <mutex>
#include <atomic>
#include <thread>
#include <chrono>
#include <rm_interfaces/msg/serial_receive_data.hpp>
#include <rclcpp/rclcpp.hpp>

// 添加必要的头文件
#include <memory>
#include <optional>  // 用于可选的返回值
// sendmsg 类
class sendmsg : public rclcpp::Node {
public:
    sendmsg()
        : Node("sendmsg") {
        // 创建发布器，发布到 SerialReceiveData 话题，队列大小为 10
        publisher_ = this->create_publisher<rm_interfaces::msg::SerialReceiveData>("SerialReceiveData", 10);
        // 支持指定伪终端或实际串口，默认设备和波特率保持原值。
        uart_.device_path_ = this->declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
        uart_.speed_ = this->declare_parameter<int>("baud_rate", 115200);
        command_subscriber_ = this->create_subscription<rm_interfaces::msg::SerialCommand>(
            "/SerialCommand", rclcpp::QoS(1),
            std::bind(&sendmsg::command_callback, this, std::placeholders::_1));
        // 创建定时器，每 50ms 调用一次回调函数
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&sendmsg::timer_callback, this));
    }

private:
    //接收串口消息
    bool receiveData(UartTransporter &uart) {
        uint8_t package[44];
        uint8_t header1="s";
        uint8_t header2="p";
        
        if (!uart.open()) {
            std::cout << "Failed to open serial port" << std::endl;
            return false;
        }
        // 读取数据
        // 非阻塞读取；不足一帧时保留内核缓冲区数据，避免读取回调卡住发送回调。
        if (!prepareNonBlocking(uart)) {
            return false;
        }
        int available = 0;
        if (::ioctl(uart.fd_, FIONREAD, &available) < 0) {
            RCLCPP_ERROR(this->get_logger(), "查询串口接收缓冲区失败: %s", std::strerror(errno));
            uart.close();
            return false;
        }
        if (available < static_cast<int>(sizeof(package))) {
            return false;
        }
        if (uart.read(package, sizeof(package)) == sizeof(package)) {
            if (header1 == package[0]&&package[1] == header2) {
                is_recover = package[2];
                self_status = package[3];
                zone_status = package[4];
                is_defence = package[5];
                std::memcpy(&hp,&package[6],sizeof(float));
                return true;
            }else {
                std::cout << "Failed to open serial port\n";
                std::cout << "invaild package header\n";
                return false;
            }
        }
        return false;
    }

    void timer_callback() {

        // 创建要发布的消息
        auto msg = rm_interfaces::msg::SerialReceiveData();

        if (receiveData(uart_)) {
            // 根据实际需求将浮点数映射到消息字段
            msg.judge_system_data.hp = hp;
            RCLCPP_INFO(this->get_logger(), "发布hp: %f", msg.judge_system_data.hp);

            msg.judge_system_data.zone_status = zone_status;
            RCLCPP_INFO(this->get_logger(), "发布zone_status: %d", msg.judge_system_data.zone_status);
            msg.judge_system_data.self_status = self_status;

            msg.judge_system_data.is_defence = is_defence;
            RCLCPP_INFO(this->get_logger(), "发布is_defence: %d", msg.judge_system_data.is_defence);

            msg.judge_system_data.is_attack = is_attack;
            RCLCPP_INFO(this->get_logger(), "发布is_attack: %d", msg.judge_system_data.is_attack);
            msg.judge_system_data.is_recover = is_recover;

        } else {
              // 没有收到有效帧时不发布零值消息，由订阅端判断数据超时。
              // msg.judge_system_data.hp = 400.0;
              // msg.judge_system_data.zone_status = false;
              // msg.judge_system_data.is_defence = false;
              // msg.judge_system_data.is_attack = false;
              // RCLCPP_INFO(this->get_logger(), "使用默认值...........................");
              return;
        }

        // 发布消息
        publisher_->publish(msg);
    }

    // 成员变量
    // 发送使用非阻塞 fd，处理短写和 EINTR，并限制等待时间。
    bool prepareNonBlocking(UartTransporter &uart) {
        const int flags = ::fcntl(uart.fd_, F_GETFL, 0);
        if (flags < 0 || ::fcntl(uart.fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
            RCLCPP_ERROR(this->get_logger(), "设置串口非阻塞模式失败: %s", std::strerror(errno));
            uart.close();
            return false;
        }
        return true;
    }

    void command_callback(const rm_interfaces::msg::SerialCommand::SharedPtr msg) {
        if (!uart_.open()) {
            RCLCPP_ERROR(this->get_logger(), "打开串口失败，命令未发送: %s",
                         uart_.errorMessage().c_str());
            return;
        }
        if (!prepareNonBlocking(uart_)) {
            return;
        }
        auto frame = cod_serial::encodeSerialCommand(msg->command1, msg->command2, msg->command3);
        std::size_t offset = 0;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        while (offset < frame.size()) {
            if (std::chrono::steady_clock::now() >= deadline) {
                errno = ETIMEDOUT;
                break;
            }
            const int written = uart_.writeBuffer(
                frame.data() + offset, static_cast<int>(frame.size() - offset));
            if (written > 0) {
                offset += static_cast<std::size_t>(written);
                continue;
            }
            if (written < 0 && errno == EINTR) {
                continue;
            }
            if (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                break;
            }
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - std::chrono::steady_clock::now()).count();
            if (remaining <= 0) {
                errno = ETIMEDOUT;
                break;
            }
            pollfd descriptor{uart_.fd_, POLLOUT, 0};
            const int ready = ::poll(&descriptor, 1, static_cast<int>(remaining));
            if (ready < 0 && errno == EINTR) {
                continue;
            }
            if (ready <= 0 || (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))) {
                if (ready >= 0) {
                    errno = ready == 0 ? ETIMEDOUT : EIO;
                }
                break;
            }
        }
        if (offset != frame.size()) {
            RCLCPP_ERROR(this->get_logger(), "串口命令发送失败 (%zu/%zu 字节): %s",
                         offset, frame.size(), std::strerror(errno));
            uart_.close();
            return;
        }
        RCLCPP_DEBUG(this->get_logger(), "串口已写入 command1=%d command2=%d command3=%d",
                     msg->command1, msg->command2, msg->command3);
    }

    rclcpp::Subscription<rm_interfaces::msg::SerialCommand>::SharedPtr command_subscriber_;
    rclcpp::Publisher<rm_interfaces::msg::SerialReceiveData>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    UartTransporter uart_{"/dev/ttyACM0",115200};
    float hp = 400.0;
    bool self_status = false;
    bool is_defence = false;
    bool is_attack = false;
    bool is_recover = false;
    bool zone_status = false;
};

// 主函数
int main(int argc, char *argv[]) {
    // 初始化 ROS2
    rclcpp::init(argc, argv);


    // 创建 sendmsg 节点，传入 CODSerial 对象
    auto node = std::make_shared<sendmsg>();

    while (rclcpp::ok()) {
        // 处理ROS2事件，包括定时器回调
        rclcpp::spin_some(node);

        // 这里可以添加其他自定义任务
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // 关闭 ROS2
    rclcpp::shutdown();

    return 0;
}
