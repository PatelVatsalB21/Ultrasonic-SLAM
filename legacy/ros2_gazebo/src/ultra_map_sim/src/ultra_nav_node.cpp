#include <rclcpp/rclcpp.hpp>
#include "ultra_nav.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<UltraNav>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
