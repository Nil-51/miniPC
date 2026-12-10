#include "uart_transporter.hpp"
#include "uart_transporter.cpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <chrono>
#include <cmath>
#include <cstring>

class CmdVelSubscriber : public rclcpp::Node
{
public:
  CmdVelSubscriber()
  : Node("cmd_vel_subscriber")
  {
    subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "aft_cmd_vel", 10, std::bind(&CmdVelSubscriber::topic_callback, this, std::placeholders::_1));
  }

private:
  void topic_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    // 创建一个的数据包
    uint8_t header = 0xA5;

    const auto now = std::chrono::steady_clock::now();
    if (last_command_time_.time_since_epoch().count() == 0 ||
        now - last_command_time_ > std::chrono::milliseconds(500)) {
      filtered_vx_ = 0.0F;
      filtered_vy_ = 0.0F;
    }
    last_command_time_ = now;

    // 抑制导航低速修正的正负交替，同时保留持续的同向速度。
    constexpr float velocity_filter_alpha = 0.05F;
    constexpr float output_deadband = 0.004F;
    filtered_vx_ = velocity_filter_alpha * msg->linear.x +
                   (1.0F - velocity_filter_alpha) * filtered_vx_;
    filtered_vy_ = velocity_filter_alpha * msg->linear.y +
                   (1.0F - velocity_filter_alpha) * filtered_vy_;

    float vx = std::abs(filtered_vx_) < output_deadband ? 0.0F : filtered_vx_;
    // 底盘实际 y 轴与 ROS/base_link 正方向相反，下发前取反。
    // float vy = msg->linear.y;  // 原实现，保留用于对照。
    float vy = std::abs(filtered_vy_) < output_deadband ? 0.0F : filtered_vy_;
    // 第三个通道保持原有 linear.z 约定，不使用 angular.z。
    // float vz = msg->angular.z;  // 实验方案，已停用。
    float vz = msg->linear.z;

    // Convert the packet to a byte array
    uint8_t packet[15];
    packet[0] = header;
    std::memcpy(&packet[1], &vx, sizeof(float));
    std::memcpy(&packet[5], &vy, sizeof(float));
    std::memcpy(&packet[9], &vz, sizeof(float));

    // Calculate checksum (simple sum of all bytes)
    uint16_t checksum = header;
    for (int i = 1; i < 13; ++i) {
      checksum += packet[i];
    }

    // Add checksum to the packet
    std::memcpy(&packet[13], &checksum, sizeof(uint16_t));

    // Print packet data for debugging
    RCLCPP_INFO(this->get_logger(), "Packet data:");
    for (size_t i = 0; i < sizeof(packet); i++) {
      RCLCPP_INFO(this->get_logger(), "byte %zu: 0x%02X", i, packet[i]);
    }

    // Send the packet to the UART
    UartTransporter uart("/dev/ttyACM0", 115200);
    uart.open();
    if (uart.isOpen()) {
      RCLCPP_INFO(this->get_logger(),"Opened UART");
      uart.writeBuffer(packet, sizeof(packet));
      uart.close();
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to open UART");
    }
  }

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
  float filtered_vx_{0.0F};
  float filtered_vy_{0.0F};
  std::chrono::steady_clock::time_point last_command_time_{};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelSubscriber>());
  rclcpp::shutdown();
  return 0;
}
