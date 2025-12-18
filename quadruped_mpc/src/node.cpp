#include <quadruped_mpc/node.hpp>

MpcNode::MpcNode() : Node("mpc_node") {
  
  // === 1. ROBOT PARAMETERS (Paper-conform, static) ===
  
  // Mass [kg] - Cheetah 3: ~41 kg
  declare_parameter<double>("robot.mass", 41.0);
  
  // Gravitational acceleration [m/s²]
  declare_parameter<double>("robot.g", 9.81);
  
  // Friction coefficient μ - typically 0.6 for rubber feet
  declare_parameter<double>("robot.mu", 0.6);
  
  // Minimum vertical force [N] - foot can only push, not pull
  declare_parameter<double>("robot.f_min", 0.0);
  
  // Maximum vertical force [N] - Cheetah 3: ~300N per foot
  declare_parameter<double>("robot.f_max", 300.0);
  
  // Inertia tensor diagonal [Ixx, Iyy, Izz] in kg·m²
  // Cheetah 3 typical: [0.5, 0.8, 0.3]
  declare_parameter<std::vector<double>>("robot.I_body", 
    std::vector<double>{0.5, 0.8, 0.3});
  
  // === 2. MPC PARAMETERS (Paper-conform, static for gait) ===
  
  // Time step Δt [s] - Paper: 0.03-0.05s
  declare_parameter<double>("mpc.dt", 0.03);
  
  // Horizon length k - Paper: 10-16 steps
  declare_parameter<int>("mpc.N", 12);
  
  // Maximum QP iterations
  declare_parameter<int>("mpc.max_iter", 100);
  
  // Convergence tolerance
  declare_parameter<double>("mpc.tol", 1e-4);
  
  // α for R = α·I (Paper Equation 28) - Force weighting
  declare_parameter<double>("mpc.alpha", 0.01);
  
  // Q-Matrix diagonal weights (13 states: Θ(3), P(3), ω(3), v(3), g(1))
  // Paper IV.B: only xy-velocity, xy-position, z, yaw, yaw-rate ≠ 0, rest 0
  declare_parameter<std::vector<double>>("mpc.Q_weights",
    std::vector<double>{
      0.0,   // φ (roll) - always 0 in reference
      0.0,   // θ (pitch) - always 0 in reference
      0.5,   // ψ (yaw) - important
      1.0,   // x position [m]
      1.0,   // y position [m]
      10.0,  // z position [m] - VERY important for height control!
      0.05,  // ω_x (roll rate) [rad/s] - always 0 in reference
      0.05,  // ω_y (pitch rate) [rad/s] - always 0 in reference
      0.02,  // ω_z (yaw rate) [rad/s] - important
      0.1,   // v_x (x velocity) [m/s] - important
      0.1,   // v_y (y velocity) [m/s] - important
      1.0,   // v_z (z velocity) [m/s] - always 0 in reference
      0.0    // g (gravity state) - constant
    });
  
  // === 3. READ PARAMETERS ===
  
  robot_m_ = get_parameter("robot.mass").as_double();
  robot_g_ = get_parameter("robot.g").as_double();
  robot_mu_ = get_parameter("robot.mu").as_double();
  robot_f_min_ = get_parameter("robot.f_min").as_double();
  robot_f_max_ = get_parameter("robot.f_max").as_double();
  
  // Read and validate I_body parameter
  auto I_body_vec = get_parameter("robot.I_body").as_double_array();
  if (I_body_vec.size() != 3) {
    RCLCPP_FATAL(get_logger(), 
      "I_body must have exactly 3 diagonal elements [Ixx, Iyy, Izz]");
    throw std::runtime_error("Invalid I_body parameter");
  }
  
  // Initialize I_body as Eigen matrix (diagonal)
  robot_I_body_ = Eigen::Matrix3d::Zero();
  for (int i = 0; i < 3; ++i) {
    robot_I_body_(i, i) = I_body_vec[i];
  }
  
  // Read MPC parameters
  mpc_dt_ = get_parameter("mpc.dt").as_double();
  mpc_N_ = get_parameter("mpc.N").as_int();
  mpc_max_iter_ = get_parameter("mpc.max_iter").as_int();
  mpc_tol_ = get_parameter("mpc.tol").as_double();
  mpc_alpha_ = get_parameter("mpc.alpha").as_double();
  
  // Read and validate Q-Matrix weights
  auto Q_weights_vec = get_parameter("mpc.Q_weights").as_double_array();
  if (Q_weights_vec.size() != 13) {
    RCLCPP_FATAL(get_logger(), 
      "Q_weights must have exactly 13 elements for 13 states");
    throw std::runtime_error("Invalid Q_weights parameter");
  }
  
  // Initialize Q-Matrix (13x13, diagonal)
  mpc_Q_ = Eigen::MatrixXd::Zero(13, 13);
  for (int i = 0; i < 13; ++i) {
    mpc_Q_(i, i) = Q_weights_vec[i];
  }
  
  // Initialize R-Matrix (12x12, R = α·I) for 4 legs × 3 forces
  mpc_R_ = mpc_alpha_ * Eigen::MatrixXd::Identity(12, 12);
  
  // === 4. LOGGING AND VALIDATION ===
  
  RCLCPP_INFO(get_logger(), "========================================");
  RCLCPP_INFO(get_logger(), "MPC NODE INITIALIZED (Cheetah-3 Paper)");
  RCLCPP_INFO(get_logger(), "========================================");
  
  RCLCPP_INFO(get_logger(), "ROBOT PARAMETERS:");
  RCLCPP_INFO(get_logger(), "  Mass: %.2f kg", robot_m_);
  RCLCPP_INFO(get_logger(), "  Gravity: %.2f m/s²", robot_g_);
  RCLCPP_INFO(get_logger(), "  Friction μ: %.2f", robot_mu_);
  RCLCPP_INFO(get_logger(), "  Force limits: [%.1f, %.1f] N", 
              robot_f_min_, robot_f_max_);
  RCLCPP_INFO(get_logger(), "  Inertia I_body: diag([%.3f, %.3f, %.3f]) kg·m²",
              robot_I_body_(0,0), robot_I_body_(1,1), robot_I_body_(2,2));
  
  RCLCPP_INFO(get_logger(), "MPC PARAMETERS:");
  RCLCPP_INFO(get_logger(), "  Δt: %.3f s, N: %d, Frequency: %.1f Hz", 
              mpc_dt_, mpc_N_, 1.0 / mpc_dt_);
  RCLCPP_INFO(get_logger(), "  Horizon: %.3f s", mpc_dt_ * mpc_N_);
  RCLCPP_INFO(get_logger(), "  QP: max_iter=%d, tol=%.0e", 
              mpc_max_iter_, mpc_tol_);
  RCLCPP_INFO(get_logger(), "  R = α·I with α = %.4f", mpc_alpha_);
  
  RCLCPP_INFO(get_logger(), "Q MATRIX WEIGHTS (diagonal):");
  const char* state_names[] = {"φ(roll)", "θ(pitch)", "ψ(yaw)", 
                               "x", "y", "z", 
                               "ω_x", "ω_y", "ω_z", 
                               "v_x", "v_y", "v_z", "g"};
  for (int i = 0; i < 13; ++i) {
    RCLCPP_INFO(get_logger(), "  [%2d] %-8s: %7.3f", 
                i, state_names[i], mpc_Q_(i,i));
  }
  
  // Parameter validation
  if (mpc_dt_ <= 0.0 || mpc_dt_ > 0.1) {
    RCLCPP_WARN(get_logger(), 
      "mpc.dt=%.3fs outside typical range 0.01-0.1s", mpc_dt_);
  }
  
  if (mpc_N_ < 5 || mpc_N_ > 30) {
    RCLCPP_WARN(get_logger(), 
      "mpc.N=%d outside typical range 5-30", mpc_N_);
  }
  
  if (robot_m_ <= 0.0) {
    RCLCPP_FATAL(get_logger(), "Robot mass must be positive");
    throw std::runtime_error("Invalid robot mass");
  }
  
  // === 5. INITIALIZE MPC TIMER ===
  
  // Timer with fixed frequency (as in paper: 25-50 Hz)
  int mpc_period_ms = static_cast<int>(mpc_dt_ * 1000.0);
  mpc_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(mpc_period_ms),
    std::bind(&MpcNode::mpcTimerCallback, this)
  );
  
  RCLCPP_INFO(get_logger(), "MPC timer started at %d Hz (%d ms period)", 
              1000 / mpc_period_ms, mpc_period_ms);
  RCLCPP_INFO(get_logger(), "========================================");
}
// In node.cpp (after the constructor)

void MpcNode::mpcTimerCallback() {
  // Start time for performance measurement
  auto start_time = std::chrono::high_resolution_clock::now();
  
  try {
    // === 1. READ CURRENT STATE ===
    // (Will be replaced by state estimation later)
    Eigen::VectorXd x_current(13);
    x_current.setZero();
    
    // Example values for testing (later from actual sensors)
    x_current(2) = 0.1;   // ψ (yaw) = 0.1 rad
    x_current(5) = 0.4;   // z = 0.4 m (height)
    x_current(9) = 0.5;   // v_x = 0.5 m/s
    x_current(10) = 0.0;  // v_y = 0.0 m/s
    x_current(12) = robot_g_; // Gravity state = g
    
    // === 2. GENERATE REFERENCE TRAJECTORY ===
    // (Paper section IV.B: simple reference)
    std::vector<Eigen::VectorXd> x_ref_sequence;
    std::vector<double> psi_sequence;
    std::vector<std::array<Eigen::Vector3d, 4>> r_i_sequence;
    
    for (int n = 0; n < mpc_N_; ++n) {
      // Simple reference (constant velocity)
      Eigen::VectorXd x_ref(13);
      x_ref.setZero();
      
      // Only these values are != 0 (Paper IV.B)
      x_ref(2) = 0.1;               // ψ (yaw)
      x_ref(3) = 0.5 * mpc_dt_ * n; // x position (integrated)
      x_ref(4) = 0.0;               // y position
      x_ref(5) = 0.4;               // z position (constant height)
      x_ref(8) = 0.0;               // ω_z (yaw rate)
      x_ref(9) = 0.5;               // v_x (x velocity)
      x_ref(10) = 0.0;              // v_y (y velocity)
      x_ref(12) = robot_g_;         // Gravity state
      
      x_ref_sequence.push_back(x_ref);
      psi_sequence.push_back(x_ref(2));
      
      // Foot positions (example, later from heuristic Eq. 33)
      std::array<Eigen::Vector3d, 4> foot_positions;
      foot_positions[0] = Eigen::Vector3d(0.3, 0.2, -0.1);  // front left
      foot_positions[1] = Eigen::Vector3d(0.3, -0.2, -0.1); // front right
      foot_positions[2] = Eigen::Vector3d(-0.3, 0.2, -0.1); // rear left
      foot_positions[3] = Eigen::Vector3d(-0.3, -0.2, -0.1);// rear right
      
      r_i_sequence.push_back(foot_positions);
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
    
    if (callback_counter % 10 == 0) {  // Log every 10 iterations
      RCLCPP_DEBUG(get_logger(), 
        "MPC iteration %d: %.2f ms (%.1f%% of dt=%.0fms)", 
        callback_counter, computation_time_ms,
        (computation_time_ms / (mpc_dt_ * 1000.0)) * 100.0,
        mpc_dt_ * 1000.0);
    }
    
    // Warning if computation takes too long
    if (computation_time_ms > mpc_dt_ * 1000.0 * 0.8) {
      RCLCPP_WARN(get_logger(), 
        "MPC computation took %.2f ms (%.1f%% of dt)", 
        computation_time_ms,
        (computation_time_ms / (mpc_dt_ * 1000.0)) * 100.0);
    }
    
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "MPC callback failed: %s", e.what());
  }
}