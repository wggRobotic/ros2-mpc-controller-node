#pragma once
#include <Eigen/Dense>
#include <array>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <vector>
#include <rclcpp/qos.hpp>
#include <qpOASES.hpp>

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

  // Common dimensions / buffer limits
  static constexpr int STATE_DIM = 13;
  static constexpr int INPUT_DIM = 12;
  static constexpr int MAX_N = 32; // max supported horizon length for buffers

  using Matrix13 = Eigen::Matrix<double, STATE_DIM, STATE_DIM>;
  using Matrix13x12 = Eigen::Matrix<double, STATE_DIM, INPUT_DIM>;
  using Matrix12 = Eigen::Matrix<double, INPUT_DIM, INPUT_DIM>;
  using Vector13 = Eigen::Matrix<double, STATE_DIM, 1>;

  // Cached discrete A matrix
  Eigen::MatrixXd A_hat_cached_;
  bool A_hat_valid_ = false;

  // Preallocated buffers to avoid per-cycle allocations (dynamic to avoid huge stack objects)
  Eigen::MatrixXd B_qp_buffer_;
  Eigen::MatrixXd H_buffer_;
  Eigen::VectorXd g_buffer_;
  std::array<Matrix13, MAX_N> A_powers_buffer_;

  // Timer for MPC execution
  rclcpp::TimerBase::SharedPtr mpc_timer_;

  // MPC callback function
  void mpcTimerCallback();

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void twistCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr force_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;


  Matrix13x12 computeBhat(double psi,
                          const std::array<Eigen::Vector3d, 4> &r_i);
  Eigen::MatrixXd computeAhat();
  struct HGSolution {
  Eigen::MatrixXd H;
  Eigen::VectorXd g;
};
  Eigen::MatrixXd computeH(const std::vector<Matrix13x12> &B_hat_sequence);
  Eigen::VectorXd computeg(const Eigen::VectorXd &x0,
                           const std::vector<Matrix13x12> &B_hat_sequence,
                           const std::vector<Eigen::VectorXd> &x_ref_sequence);
  Eigen::VectorXd solveQPWithConstraints(
    const Eigen::MatrixXd& H, 
    const Eigen::VectorXd& g,
    const std::vector<bool>& foot_contact);
  void publishForces(const Eigen::Matrix<double, 3, 4> &forces);

  // qpOASES solver instance (hotstart across cycles)
  qpOASES::QProblem qp_solver_{0, 0};
  bool qp_initialized_ = false;
  int qp_nv_ = 0;
  int qp_nc_ = 0;

  // Counter for logging
  int iteration_count_ = 0;
  double yaw = 0.0;
  nav_msgs::msg::Odometry::SharedPtr odometry_data_;
  geometry_msgs::msg::Twist::SharedPtr twist_data_;
};
