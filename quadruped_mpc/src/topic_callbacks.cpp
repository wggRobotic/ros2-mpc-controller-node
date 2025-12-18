#include <quadruped_mpc/node.hpp>
void MpcNode::twistCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
  // Process twist message
  static bool first_message = true;
  if (first_message) {
    RCLCPP_INFO(this->get_logger(), "Received first Twist message");
    first_message = false;
  }
  this->twist_data_ = msg;
}

double quaternionToYaw(double x, double y, double z, double w) {
  Eigen::Quaterniond q(w, x, y, z); // Achtung: Eigen nimmt (w, x, y, z)
  return q.toRotationMatrix().eulerAngles(2, 1, 0)[0];
}

void MpcNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  // Process odometry message
  static bool first_message = true;
  if (first_message) {
    RCLCPP_INFO(this->get_logger(), "Received first Odometry message");
    first_message = false;
  }
  double x = msg->pose.pose.orientation.x;
  double y = msg->pose.pose.orientation.y;
  double z = msg->pose.pose.orientation.z;
  double w = msg->pose.pose.orientation.w;
  this->yaw = quaternionToYaw(x, y, z, w);

  this->odometry_data_ = msg;
}