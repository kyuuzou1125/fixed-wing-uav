#include "uav_controller/uav_controller.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[])
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<uav_controller::UavController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}