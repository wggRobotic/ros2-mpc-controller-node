#include <quadruped_mpc/node.hpp>

void MpcNode::mpcTimerCallback() {
  // Start time for performance measurement
  auto start_time = std::chrono::high_resolution_clock::now();

  try {
    // === 1. READ CURRENT STATE ===
    Eigen::VectorXd x_current(13);
    x_current.setZero();
    x_current(2) = this->yaw;                                  // ψ (yaw) [rad]
    x_current(5) = 0.4;                                        // z (height) [m]
    x_current(9) = this->odometry_data_->twist.twist.linear.x; // v_x [m/s]
    x_current(10) = this->odometry_data_->twist.twist.linear.y; // v_y [m/s]
    x_current(12) = robot_g_; // Gravity state = g

    // === 2. GENERATE REFERENCE TRAJECTORY ===
    // (Paper section IV.B: simple reference with integration from current
    // state)
    std::vector<Eigen::VectorXd> x_ref_sequence;
    std::vector<double> psi_sequence;
    std::vector<std::array<Eigen::Vector3d, 4>> r_i_sequence;

    // Operator commands
    double yaw_rate_cmd = this->twist_data_->angular.z; // ω_z [rad/s]
    double vx_body_cmd = this->twist_data_->linear.x; // v_x in BODY frame [m/s]
    double vy_body_cmd = this->twist_data_->linear.y; // v_y in BODY frame [m/s]
    double z_cmd = 0.4;                               // desired height [m]

    // Start integration from CURRENT robot state (from state estimation)
    double yaw_integrated = x_current(2); // Start at CURRENT yaw
    double x_integrated = x_current(3);   // Start at CURRENT x position
    double y_integrated = x_current(4);   // Start at CURRENT y position

    for (int n = 0; n < mpc_N_; ++n) {
      // Time for this MPC step (n=0 is FIRST future step)
      double t = (n + 1) * mpc_dt_; // n+1 because we're predicting future

      // --- INTEGRATE REFERENCE FROM CURRENT STATE ---
      // 1. Integrate yaw: ψ(t) = ψ_current + ∫ ω_z dt
      yaw_integrated += yaw_rate_cmd * mpc_dt_;

      // 2. Transform body velocities to world frame using CURRENT yaw
      //    v_world = R_z(ψ) * v_body
      double cos_yaw = cos(yaw_integrated);
      double sin_yaw = sin(yaw_integrated);

      double vx_world = cos_yaw * vx_body_cmd - sin_yaw * vy_body_cmd;
      double vy_world = sin_yaw * vx_body_cmd + cos_yaw * vy_body_cmd;

      // 3. Integrate position: x(t) = x_current + ∫ v_world dt
      x_integrated += vx_world * mpc_dt_;
      y_integrated += vy_world * mpc_dt_;

      // --- BUILD REFERENCE STATE VECTOR ---
      Eigen::VectorXd x_ref(13);
      x_ref.setZero();

      // States determined by INTEGRATION (Paper: "determined by integrating"):
      x_ref(2) = yaw_integrated; // ψ (yaw) - integrated from ω_z
      x_ref(3) = x_integrated;   // x position - integrated from v_x
      x_ref(4) = y_integrated;   // y position - integrated from v_y

      // Direct operator commands (Paper: "commanded directly"):
      x_ref(5) = z_cmd;        // z position (constant height)
      x_ref(8) = yaw_rate_cmd; // ω_z (yaw rate) - command
      x_ref(9) = vx_body_cmd;  // v_x in BODY frame - command
      x_ref(10) = vy_body_cmd; // v_y in BODY frame - command
      x_ref(12) = robot_g_;    // Gravity state

      // States ALWAYS 0 in reference (Paper: "always set to 0"):
      // x_ref(0) = 0.0;  // φ (roll)
      // x_ref(1) = 0.0;  // θ (pitch)
      // x_ref(6) = 0.0;  // ω_x (roll rate)
      // x_ref(7) = 0.0;  // ω_y (pitch rate)
      // x_ref(11) = 0.0; // v_z (z velocity)

      // Store reference for MPC
      x_ref_sequence.push_back(x_ref);
      psi_sequence.push_back(x_ref(2));

      // --- COMPUTE r_i (lever arms from COM to feet) ---
      // Use forward kinematics to get CURRENT foot positions
      // Simplified: fixed positions relative to COM in body frame
      std::array<Eigen::Vector3d, 4> r_i_body = {
          Eigen::Vector3d(
              0.3, 0.2,
              -0.4), // front left (0.3m forward, 0.2m left, 0.4m below COM)
          Eigen::Vector3d(0.3, -0.2, -0.4), // front right
          Eigen::Vector3d(-0.3, 0.2, -0.4), // rear left
          Eigen::Vector3d(-0.3, -0.2, -0.4) // rear right
      };

      // Transform to world coordinates using FUTURE robot orientation
      // r_i_world = R_z(ψ_future) * r_i_body
      std::array<Eigen::Vector3d, 4> r_i_world;
      Eigen::Matrix3d R_future;
      R_future << cos(yaw_integrated), -sin(yaw_integrated), 0,
          sin(yaw_integrated), cos(yaw_integrated), 0, 0, 0, 1;

      for (int leg = 0; leg < 4; ++leg) {
        r_i_world[leg] = R_future * r_i_body[leg];
      }

      r_i_sequence.push_back(r_i_world);

      // Log first few steps for debugging
      if (n < 3) {
        RCLCPP_DEBUG(get_logger(),
                     "Ref step %d: ψ=%.3f, x=%.3f, y=%.3f (from ψ_curr=%.3f, "
                     "x_curr=%.3f, y_curr=%.3f)",
                     n, x_ref(2), x_ref(3), x_ref(4), x_current(2),
                     x_current(3), x_current(4));
      }
    }

    // === 3. COMPUTE B̂[n] MATRICES ===
    // (Paper: B̂[n] = B_c(ψ, r_i) discretized)
    std::vector<Eigen::MatrixXd> B_hat_sequence;
    for (int n = 0; n < mpc_N_; ++n) {
      Eigen::MatrixXd B_hat = computeBhat(psi_sequence[n], r_i_sequence[n]);
      B_hat_sequence.push_back(B_hat);
    }

    // === 4. BUILD QP ===
    // (Paper Equations 31-32)
    Eigen::MatrixXd H = computeH(B_hat_sequence);
    Eigen::VectorXd g = computeg(x_current, B_hat_sequence, x_ref_sequence);

    // === 5. SOLVE QP ===
    // (Actual solver will be added here later)
    Eigen::VectorXd U_opt = solveQP(H, g);

    // === 6. EXTRACT FORCES AND PUBLISH ===
    // First 12 values = forces for 4 legs × 3 dimensions
    Eigen::Map<Eigen::Matrix<double, 3, 4>> forces(U_opt.data());
    publishForces(forces);

    // === 7. PERFORMANCE LOGGING ===
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);

    double computation_time_ms = duration.count() / 1000.0;

    // Monitor computation time
    static int callback_counter = 0;
    callback_counter++;

    if (callback_counter % 10 == 0) { // Log every 10 iterations
      RCLCPP_DEBUG(
          get_logger(), "MPC iteration %d: %.2f ms (%.1f%% of dt=%.0fms)",
          callback_counter, computation_time_ms,
          (computation_time_ms / (mpc_dt_ * 1000.0)) * 100.0, mpc_dt_ * 1000.0);
    }

    // Warning if computation takes too long
    if (computation_time_ms > mpc_dt_ * 1000.0 * 0.8) {
      RCLCPP_WARN(get_logger(), "MPC computation took %.2f ms (%.1f%% of dt)",
                  computation_time_ms,
                  (computation_time_ms / (mpc_dt_ * 1000.0)) * 100.0);
    }

  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "MPC callback failed: %s", e.what());
  }
}