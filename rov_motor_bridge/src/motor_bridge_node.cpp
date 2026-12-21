#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rov_motor_bridge/motor_firmware_simulator.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace rov_motor_bridge
{

class MotorBridgeNode : public rclcpp::Node
{
public:
  MotorBridgeNode()
  : Node("motor_bridge_node")
  {
    MotorSimConfig sim_config;
    sim_config.max_rpm = declare_parameter<double>("max_rpm", 3000.0);
    sim_config.min_rpm_deadband = declare_parameter<double>("min_rpm_deadband", 25.0);
    sim_config.time_constant_sec = declare_parameter<double>("time_constant_sec", 0.15);
    sim_config.max_rpm_per_sec = declare_parameter<double>("max_rpm_per_sec", 6000.0);
    sim_config.linear_gain = declare_parameter<double>("linear_gain", 1000.0);
    sim_config.lateral_gain = declare_parameter<double>("lateral_gain", 1000.0);
    sim_config.angular_gain = declare_parameter<double>("angular_gain", 500.0);

    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 50.0);
    if (!std::isfinite(publish_rate_hz_) || publish_rate_hz_ <= 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "Invalid publish_rate_hz (%.3f); falling back to 50.0 Hz", publish_rate_hz_);
      publish_rate_hz_ = 50.0;
    }

    cmd_timeout_sec_ = declare_parameter<double>("cmd_timeout_sec", 0.5);
    if (!std::isfinite(cmd_timeout_sec_) || cmd_timeout_sec_ < 0.0) {
      cmd_timeout_sec_ = 0.0;
    }

    simulator_.setConfig(sim_config);
    last_cmd_time_ = now();

    actual_msg_.data.resize(MotorFirmwareSimulator::kNumMotors, 0.0);
    target_msg_.data.resize(MotorFirmwareSimulator::kNumMotors, 0.0);

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      std::bind(&MotorBridgeNode::onCmdVel, this, std::placeholders::_1));

    actual_rpm_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("motor_rpm", 10);
    target_rpm_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("motor_target_rpm", 10);

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&MotorBridgeNode::onTimer, this));

    RCLCPP_INFO(
      get_logger(),
      "MotorBridgeNode started (rate=%.1f Hz, max_rpm=%.0f, tau=%.2fs)",
      publish_rate_hz_, sim_config.max_rpm, sim_config.time_constant_sec);
  }

private:
  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_cmd_time_ = now();
    has_received_cmd_ = true;
    simulator_.setVelocityCommand(msg->linear.x, msg->linear.y, msg->angular.z);
  }

  void onTimer()
  {
    const double dt_sec = 1.0 / publish_rate_hz_;

    if (has_received_cmd_ && cmd_timeout_sec_ > 0.0) {
      const double elapsed = (now() - last_cmd_time_).seconds();
      if (elapsed > cmd_timeout_sec_) {
        simulator_.setVelocityCommand(0.0, 0.0, 0.0);
      }
    }

    simulator_.step(dt_sec);

    const auto & actual = simulator_.actualRpms();
    std::copy(actual.begin(), actual.end(), actual_msg_.data.begin());
    actual_rpm_pub_->publish(actual_msg_);

    const auto & target = simulator_.targetRpms();
    std::copy(target.begin(), target.end(), target_msg_.data.begin());
    target_rpm_pub_->publish(target_msg_);
  }

  MotorFirmwareSimulator simulator_;
  double publish_rate_hz_{50.0};
  double cmd_timeout_sec_{0.5};
  bool has_received_cmd_{false};
  rclcpp::Time last_cmd_time_;
  std_msgs::msg::Float64MultiArray actual_msg_;
  std_msgs::msg::Float64MultiArray target_msg_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr actual_rpm_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr target_rpm_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rov_motor_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rov_motor_bridge::MotorBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
