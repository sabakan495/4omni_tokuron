#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "omni_controller/omni_controller_node.hpp"
// socketcan_interface 側の実際のヘッダパス・クラス名に合わせて調整
#include "socketcan_interface/socketcan_interface_node.hpp"

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;

  auto omni_node = std::make_shared<omni_controller::OmniControllerNode>(options);
  auto can_node = std::make_shared<socketcan::SocketcanInterface>();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(omni_node);
  exec.add_node(can_node);
  exec.spin();

  rclcpp::shutdown();
  return 0;
}
