#include <rclcpp/rclcpp.hpp>
#include "ultra_mapper.hpp"  // Forward declaration & implementation

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<UltraMapper>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
