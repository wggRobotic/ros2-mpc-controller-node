#include <quadruped_mpc/node.hpp>
#include <cstdio>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MpcNode>());
  rclcpp::shutdown();
  return 0;
}