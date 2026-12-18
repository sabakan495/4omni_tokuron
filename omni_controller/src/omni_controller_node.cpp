#include "omni_controller/omni_controller_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace omni_controller {

OmniControllerNode::OmniControllerNode(const rclcpp::NodeOptions & options)
: Node("omni_controller_node", options) {
  wheel_radius_ = this->declare_parameter<double>("wheel_radius", 0.05);
  robot_radius_ = this->declare_parameter<double>("robot_radius", 0.25);
  gear_ratio_ = this->declare_parameter<double>("gear_ratio", 1.0);
  pole_pairs_ = this->declare_parameter<int>("pole_pairs", 7);
  max_wheel_rad_s_ = this->declare_parameter<double>("max_wheel_rad_s", 20.0);
  cmd_timeout_s_ = this->declare_parameter<double>("cmd_timeout_s", 0.5);
  add_eff_flag_ = this->declare_parameter<bool>("add_eff_flag", true);

  const double control_rate_hz = this->declare_parameter<double>("control_rate_hz", 50.0);
  const std::string cmd_vel_topic =
      this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
  const std::string can_tx_topic =
      this->declare_parameter<std::string>("can_tx_topic", "/can_tx");

  // [FL, RL, RR, FR] の VESC CAN ID と回転方向 (+1.0 or -1.0)
  const auto vesc_ids_param = this->declare_parameter<std::vector<int64_t>>(
      "vesc_ids", std::vector<int64_t>{1, 2, 3, 4});
  const auto wheel_signs_param = this->declare_parameter<std::vector<double>>(
      "wheel_signs", std::vector<double>{1.0, 1.0, 1.0, 1.0});

  if (vesc_ids_param.size() != 4 || wheel_signs_param.size() != 4) {
    throw std::runtime_error("vesc_ids and wheel_signs must have exactly 4 elements [FL, RL, RR, FR].");
  }
  if (wheel_radius_ <= 0.0 || robot_radius_ <= 0.0 || gear_ratio_ <= 0.0 ||
      pole_pairs_ <= 0 || max_wheel_rad_s_ <= 0.0 || control_rate_hz <= 0.0) {
    throw std::runtime_error("Physical and rate parameters must be positive.");
  }

  for (size_t i = 0; i < 4; ++i) {
    vesc_ids_[i] = static_cast<uint8_t>(vesc_ids_param[i] & 0xFF);
    wheel_signs_[i] = wheel_signs_param[i];
  }

  last_cmd_time_ = this->now();

  cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic, 10,
      std::bind(&OmniControllerNode::cmdVelCallback, this, std::placeholders::_1));

  can_pub_ = this->create_publisher<socketcan_interface_msgs::msg::Socketcan>(
      can_tx_topic, 10);

  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / control_rate_hz));
  timer_ = this->create_wall_timer(
      period, std::bind(&OmniControllerNode::controlLoop, this));

  RCLCPP_INFO(
      this->get_logger(),
      "OmniControllerNode started (r=%.3f m, L=%.3f m, gear=%.2f, pole_pairs=%d, IDs=[%u,%u,%u,%u])",
      wheel_radius_, robot_radius_, gear_ratio_, pole_pairs_,
      vesc_ids_[0], vesc_ids_[1], vesc_ids_[2], vesc_ids_[3]);
}

void OmniControllerNode::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
  target_vx_ = msg->linear.x;
  target_vy_ = msg->linear.y;
  target_wz_ = msg->angular.z;
  last_cmd_time_ = this->now();
  has_cmd_ = true;
}

void OmniControllerNode::controlLoop() {
  std::array<double, 4> wheel_rad_s{0.0, 0.0, 0.0, 0.0};

  const bool timed_out =
      !has_cmd_ || (this->now() - last_cmd_time_).seconds() > cmd_timeout_s_;

  if (!timed_out) {
    const double cx = kInvSqrt2 * target_vx_;
    const double cy = kInvSqrt2 * target_vy_;
    const double rot = robot_radius_ * target_wz_;

    // ROS座標系 (+x:前, +y:左, +wz:CCW) / 正転: 機体中心まわりCCW接線方向
    const std::array<double, 4> v_mps = {
        -cx + cy + rot,  // FL (45°)
        -cx - cy + rot,  // RL (135°)
         cx - cy + rot,  // RR (225°)
         cx + cy + rot,  // FR (315°)
    };

    double max_abs = 0.0;
    for (size_t i = 0; i < 4; ++i) {
      wheel_rad_s[i] = (v_mps[i] / wheel_radius_) * wheel_signs_[i];
      max_abs = std::max(max_abs, std::abs(wheel_rad_s[i]));
    }

    // 上限超過時は並進・旋回の比率を維持したまま全輪一様スケーリング
    if (max_abs > max_wheel_rad_s_) {
      const double scale = max_wheel_rad_s_ / max_abs;
      for (double & w : wheel_rad_s) {
        w *= scale;
      }
    }
  }

  for (size_t i = 0; i < 4; ++i) {
    const double erpm_d =
        wheel_rad_s[i] * kRadSecToRpm * gear_ratio_ * static_cast<double>(pole_pairs_);
    const int32_t erpm = static_cast<int32_t>(std::llround(erpm_d));
    publishVescRpm(vesc_ids_[i], erpm);
  }
}

void OmniControllerNode::publishVescRpm(uint8_t vesc_id, int32_t erpm) {
  socketcan_interface_msgs::msg::Socketcan msg;

  // VESC CAN_PACKET_SET_RPM: 拡張ID = (0x03 << 8) | vesc_id
  uint32_t can_id = (kVescCanPacketSetRpm << 8) | static_cast<uint32_t>(vesc_id);
  if (add_eff_flag_) {
    can_id |= kCanEffFlag;
  }

  // ▼ Socketcan.msg の定義に合わせてフィールド名を確認すること ▼
  msg.canid = can_id;      // 例: id / can_id / canid
  msg.candlc = 4;       // エラーログから candlc で確定

  // ビッグエンディアン (int32 -> 4 bytes)
  const uint32_t raw = static_cast<uint32_t>(erpm);
  msg.candata[0] = static_cast<uint8_t>((raw >> 24) & 0xFF);
  msg.candata[1] = static_cast<uint8_t>((raw >> 16) & 0xFF);
  msg.candata[2] = static_cast<uint8_t>((raw >> 8) & 0xFF);
  msg.candata[3] = static_cast<uint8_t>(raw & 0xFF);
  // ▲ ここまで確認ポイント ▲

  can_pub_->publish(msg);
}

}  // namespace omni_controller
