#pragma once
#include <Eigen/Dense>
#include <array>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <vector>
#include <rclcpp/qos.hpp>

class MpcNode : public rclcpp::Node {
public:
  MpcNode();

private:
  // Robot parameters (constant, static)
  double robot_m_;               // Total mass [kg]
  double robot_g_;               // Gravitational acceleration [m/s²]
  double robot_mu_;              // Friction coefficient
  double robot_f_min_;           // Minimum vertical force [N]
  double robot_f_max_;           // Maximum vertical force [N]
  Eigen::Matrix3d robot_I_body_; // Inertia tensor in body frame [kg·m²]

  // MPC parameters (constant for chosen gait)
  double mpc_dt_;    // Time step Δt [s] (0.03-0.05s)
  int mpc_N_;        // Horizon length k (10-16)
  int mpc_max_iter_; // Maximum QP iterations
  double mpc_tol_;   // Convergence tolerance

  // Q and R matrices (constant, diagonal)
  Eigen::MatrixXd mpc_Q_; // State weighting (13x13, diagonal)
  Eigen::MatrixXd mpc_R_; // Force weighting (12x12, R = α·I)
  double mpc_alpha_;      // α for R = α·I (Paper Eq. 28)

  // Timer for MPC execution
  rclcpp::TimerBase::SharedPtr mpc_timer_;

  // MPC callback function
  void mpcTimerCallback();

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void twistCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr force_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;


  Eigen::MatrixXd computeBhat(double psi,
                              const std::array<Eigen::Vector3d, 4> &r_i);
  Eigen::MatrixXd computeAhat();
  Eigen::MatrixXd computeH(const std::vector<Eigen::MatrixXd> &B_hat_sequence);
  Eigen::VectorXd computeg(const Eigen::VectorXd &x0,
                           const std::vector<Eigen::MatrixXd> &B_hat_sequence,
                           const std::vector<Eigen::VectorXd> &x_ref_sequence);
  Eigen::VectorXd solveQP(const Eigen::MatrixXd &H, const Eigen::VectorXd &g);
  void publishForces(const Eigen::Matrix<double, 3, 4> &forces);

  // Zähler für Logging
  int iteration_count_ = 0;
  double yaw = 0.0;
  nav_msgs::msg::Odometry::SharedPtr odometry_data_;
  geometry_msgs::msg::Twist::SharedPtr twist_data_;
};
