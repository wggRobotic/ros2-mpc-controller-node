#pragma once
#include <rclcpp/rclcpp.hpp>
#include <vector>

class MpcNode : public rclcpp::Node {
public:
  MpcNode();

private:
  // ==========================
  // robot model related params
  // ==========================
  double robot_f_min;               // Minimum vertical force for each leg
  double robot_f_max;               // Maximum vertical force for each leg
  double robot_m;                   // Total mass of the robot
  double robot_mu;                  // Coefficient of friction
  double robot_g;                   // Acceleration due to gravity
  std::vector<double> robot_I_body; // Inertia tensor in the body frame
};