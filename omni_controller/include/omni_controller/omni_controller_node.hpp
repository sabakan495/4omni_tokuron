#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "socketcan_interface_msgs/msg/socketcan.hpp"

namespace omni_controller {

class OmniControllerNode : public rclcpp::Node {
public:
  explicit OmniControllerNode(
      const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  static constexpr double kInvSqrt2 = 0.7071067811865475;  // sqrt(2) / 2
  static constexpr double kRadSecToRpm = 9.549296585513721;  // 60 / (2 * pi)
  static constexpr uint32_t kVescCanPacketSetRpm = 3;
  static constexpr uint32_t kCanEffFlag = 0x80000000U;  // Linux SocketCAN 拡張IDフラグ

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void controlLoop();
  void publishVescRpm(uint8_t vesc_id, int32_t erpm);

  // 機体・モータパラメータ
  double wheel_radius_{0.05};      // ホイール半径 r [m]
  double robot_radius_{0.25};      // 機体中心〜車輪接地点距離 L [m]
  double gear_ratio_{1.0};         // 減速比 (モータ回転数 / ホイール回転数)
  int pole_pairs_{7};              // モータ極対数 (例: 14極なら7)
  double max_wheel_rad_s_{20.0};   // ホイール最大角速度 [rad/s]
  double cmd_timeout_s_{0.5};      // /cmd_vel 途絶時の停止時間 [s]
  bool add_eff_flag_{true};        // CAN IDに CAN_EFF_FLAG (0x80000000) を付加するか

  // [FL(45°), RL(135°), RR(225°), FR(315°)]
  std::array<uint8_t, 4> vesc_ids_{1, 2, 3, 4};
  std::array<double, 4> wheel_signs_{1.0, 1.0, 1.0, 1.0};

  // 指令値状態
  double target_vx_{0.0};
  double target_vy_{0.0};
  double target_wz_{0.0};
  rclcpp::Time last_cmd_time_;
  bool has_cmd_{false};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<socketcan_interface_msgs::msg::Socketcan>::SharedPtr can_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace omni_controller
