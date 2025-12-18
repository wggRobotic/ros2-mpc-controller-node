#include <quadruped_mpc/node.hpp>

Eigen::MatrixXd MpcNode::computeBhat(double psi, 
                                    const std::array<Eigen::Vector3d, 4>& r_i) {
  // B̂ = discretized version of B_c(ψ, r_i) from Eq. 17
  
  // 1. Rotation matrix R_z(ψ) for yaw
  Eigen::Matrix3d R_z;
  R_z << cos(psi), -sin(psi), 0,
         sin(psi),  cos(psi), 0,
         0,         0,        1;
  
  // 2. Approximated inertia tensor Î (Eq. 15)
  Eigen::Matrix3d I_hat = R_z * robot_I_body_ * R_z.transpose();
  Eigen::Matrix3d I_hat_inv = I_hat.inverse();
  
  // 3. Build B_c matrix (13x12 for 4 legs × 3 forces)
  Eigen::MatrixXd B_c = Eigen::MatrixXd::Zero(13, 12);
  
  // Only rows 6-8 and 9-11 are non-zero (Paper Eq. 16):
  // - Rows 6-8:  ω̇ = Î⁻¹ * Σ(r_i × f_i)  (angular acceleration)
  // - Rows 9-11: v̇ = (1/m) * Σ f_i      (linear acceleration)
  
  for (int leg = 0; leg < 4; ++leg) {
    int col_start = leg * 3;
    Eigen::Vector3d r = r_i[leg];
    
    // Cross-product matrix [r]×
    Eigen::Matrix3d r_cross;
    r_cross << 0,    -r(2),  r(1),
               r(2),  0,    -r(0),
              -r(1),  r(0),  0;
    
    // Part for ω̇ (rows 6-8)
    B_c.block<3, 3>(6, col_start) = I_hat_inv * r_cross;
    
    // Part for v̇ (rows 9-11)
    B_c.block<3, 3>(9, col_start) = Eigen::Matrix3d::Identity() / robot_m_;
  }
  
  // 4. Discretization (zero-order hold, Paper Eq. 25-26)
  // Simple Euler discretization for now
  Eigen::MatrixXd B_hat = mpc_dt_ * B_c;
  
  return B_hat;
}

Eigen::MatrixXd MpcNode::computeAhat() {
  // Â = discretized version of A_c(ψ) from Eq. 17
  
  // A_c is mostly zero except:
  // - Rows 0-2:  Θ̇ = R_zᵀ(ψ) * ω  (Euler angle change)
  // - Rows 3-5:  Ṗ = v           (position change)
  
  // For ψ we use the average value over the horizon
  // In practice: take ψ from the reference trajectory
  
  // Simple Euler discretization
  Eigen::MatrixXd A_c = Eigen::MatrixXd::Zero(13, 13);
  
  // Block for Θ̇ = R_zᵀ(ψ) * ω (covered in computeBhat)
  // Simplified here: identity (since ψ is in B_hat)
  
  // Block for Ṗ = v
  A_c.block<3, 3>(3, 9) = Eigen::Matrix3d::Identity();
  
  // Discretization
  Eigen::MatrixXd A_hat = Eigen::MatrixXd::Identity(13, 13) + mpc_dt_ * A_c;
  
  return A_hat;
}

Eigen::MatrixXd MpcNode::computeH(const std::vector<Eigen::MatrixXd>& B_hat_sequence) {
  // H = 2 * (B_qpᵀ * L * B_qp + K)  (Paper Eq. 31)
  
  // 1. Build B_qp (condensed formulation, Paper Eq. 27)
  Eigen::MatrixXd B_qp = Eigen::MatrixXd::Zero(13 * mpc_N_, 12 * mpc_N_);
  
  Eigen::MatrixXd A_hat = computeAhat();
  Eigen::MatrixXd A_power = Eigen::MatrixXd::Identity(13, 13);
  
  for (int i = 0; i < mpc_N_; ++i) {
    for (int j = 0; j <= i; ++j) {
      if (j == 0) {
        B_qp.block<13, 12>(13*i, 12*j) = A_power * B_hat_sequence[j];
      } else {
        B_qp.block<13, 12>(13*i, 12*j) = A_power * B_hat_sequence[j];
      }
    }
    if (i < mpc_N_ - 1) {
      A_power = A_power * A_hat;
    }
  }
  
  // 2. L matrix (block diagonal with Q weights)
  Eigen::MatrixXd L = Eigen::MatrixXd::Zero(13 * mpc_N_, 13 * mpc_N_);
  for (int i = 0; i < mpc_N_; ++i) {
    L.block<13, 13>(13*i, 13*i) = mpc_Q_;
  }
  
  // 3. K matrix (block diagonal with R weights)
  Eigen::MatrixXd K = Eigen::MatrixXd::Zero(12 * mpc_N_, 12 * mpc_N_);
  for (int i = 0; i < mpc_N_; ++i) {
    K.block<12, 12>(12*i, 12*i) = mpc_R_;
  }
  
  // 4. Compute H
  Eigen::MatrixXd H = 2.0 * (B_qp.transpose() * L * B_qp + K);
  
  return H;
}

Eigen::VectorXd MpcNode::computeg(
    const Eigen::VectorXd& x0,
    const std::vector<Eigen::MatrixXd>& B_hat_sequence,
    const std::vector<Eigen::VectorXd>& x_ref_sequence) {
  
  // g = 2 * B_qpᵀ * L * (A_qp * x0 - y)  (Paper Eq. 32)
  
  // 1. Build A_qp
  Eigen::MatrixXd A_qp = Eigen::MatrixXd::Zero(13 * mpc_N_, 13);
  Eigen::MatrixXd A_hat = computeAhat();
  Eigen::MatrixXd A_power = Eigen::MatrixXd::Identity(13, 13);
  
  for (int i = 0; i < mpc_N_; ++i) {
    A_qp.block<13, 13>(13*i, 0) = A_power;
    A_power = A_power * A_hat;
  }
  
  // 2. Build B_qp (as in computeH)
  Eigen::MatrixXd B_qp = Eigen::MatrixXd::Zero(13 * mpc_N_, 12 * mpc_N_);
  A_power = Eigen::MatrixXd::Identity(13, 13);
  
  for (int i = 0; i < mpc_N_; ++i) {
    for (int j = 0; j <= i; ++j) { 
      B_qp.block<13, 12>(13*i, 12*j) = A_power * B_hat_sequence[j];
    }
    if (i < mpc_N_ - 1) {
      A_power = A_power * A_hat;
    }
  }
  
  // 3. L matrix
  Eigen::MatrixXd L = Eigen::MatrixXd::Zero(13 * mpc_N_, 13 * mpc_N_);
  for (int i = 0; i < mpc_N_; ++i) {
    L.block<13, 13>(13*i, 13*i) = mpc_Q_;
  }
  
  // 4. Build reference vector y
  Eigen::VectorXd y(13 * mpc_N_);
  for (int i = 0; i < mpc_N_; ++i) {
    y.segment<13>(13*i) = x_ref_sequence[i];
  }
  
  // 5. Compute g
  Eigen::VectorXd g = 2.0 * B_qp.transpose() * L * (A_qp * x0 - y);
  
  return g;
}

Eigen::VectorXd MpcNode::solveQP(const Eigen::MatrixXd& H, const Eigen::VectorXd& g) {
  // Placeholder for QP solution
  // Later: OSQP, qpOASES, or custom solver
  
  RCLCPP_DEBUG(get_logger(), "Solving QP: H(%tdx%td), g(%td)", 
               H.rows(), H.cols(), g.size());
  
  // Simple test solution (replace with real solver later)
  // Minimizes 0.5*xᵀHx + gᵀx without constraints for testing
  
  // Check if H is positive definite
  Eigen::LLT<Eigen::MatrixXd> llt(H);
  if (llt.info() != Eigen::Success) {
    RCLCPP_WARN(get_logger(), "H not positive definite, adding regularization");
    // Add regularization
    Eigen::MatrixXd H_reg = H + 1e-6 * Eigen::MatrixXd::Identity(H.rows(), H.cols());
    llt.compute(H_reg);
  }
  
  // Solve H * x = -g
  Eigen::VectorXd U_opt = llt.solve(-g);
  
  // Size validation
  if (U_opt.size() != 12 * mpc_N_) {
    RCLCPP_ERROR(get_logger(), "QP solution has wrong size: %td != %d", 
                 U_opt.size(), 12 * mpc_N_);
    return Eigen::VectorXd::Zero(12 * mpc_N_);
  }
  
  return U_opt;
}

void MpcNode::publishForces(const Eigen::Matrix<double, 3, 4>& forces) {
  // Publish forces as ROS2 message
  // For the leg controller or debugging
  
  static auto force_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(
    "mpc/forces", 10);
  
  auto msg = std_msgs::msg::Float64MultiArray();
  
  // Define layout
  msg.layout.dim.push_back(std_msgs::msg::MultiArrayDimension());
  msg.layout.dim[0].label = "legs";
  msg.layout.dim[0].size = 4;
  msg.layout.dim[0].stride = 12;
  
  msg.layout.dim.push_back(std_msgs::msg::MultiArrayDimension());
  msg.layout.dim[1].label = "dimensions";
  msg.layout.dim[1].size = 3;
  msg.layout.dim[1].stride = 3;
  
  // Copy data
  msg.data.resize(12);
  for (int leg = 0; leg < 4; ++leg) {
    for (int dim = 0; dim < 3; ++dim) {
      msg.data[leg * 3 + dim] = forces(dim, leg);
    }
  }
  
  force_pub->publish(msg);
  
  // Debug logging (every 10 iterations)
  static int publish_counter = 0;
  if (publish_counter++ % 10 == 0) {
    RCLCPP_DEBUG(get_logger(), "Published forces:");
    for (int leg = 0; leg < 4; ++leg) {
      RCLCPP_DEBUG(get_logger(), "  Leg %d: [%.2f, %.2f, %.2f] N",
                   leg, forces(0, leg), forces(1, leg), forces(2, leg));
    }
  }
}