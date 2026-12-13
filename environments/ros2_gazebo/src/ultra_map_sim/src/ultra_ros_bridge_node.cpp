#include <rclcpp/rclcpp.hpp>
#include "ultra_map_sim/ultra_ros_bridge.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ultra_ros::UltraRosBridge>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
