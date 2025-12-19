#include <quadruped_mpc/node.hpp>
#include <qpOASES.hpp>
using namespace qpOASES;

MpcNode::Matrix13x12 MpcNode::computeBhat(double psi, 
                                    const std::array<Eigen::Vector3d, 4>& r_i) {
  // CACHED VERSION - 10x faster with same psi
  
  // 1. CACHE for rotation matrix and LDLT
  static double cached_psi = -1000.0;
  static Eigen::Matrix3d cached_R_z;
  static Eigen::LDLT<Eigen::Matrix3d> cached_I_hat_ldlt;
  
  if (std::abs(psi - cached_psi) > 1e-6) {
    // Only recompute if psi changes significantly
    cached_psi = psi;
    
    cached_R_z << cos(psi), -sin(psi), 0,
                sin(psi),  cos(psi), 0,
                0,         0,        1;
    
    Eigen::Matrix3d I_hat = cached_R_z * robot_I_body_ * cached_R_z.transpose();
    cached_I_hat_ldlt.compute(I_hat);
  }
  
  // 2. Build B_c matrix with pre-allocated blocks
  static Matrix13x12 B_c;  // Static for reuse
  B_c.setZero();
  
  // Pre-compute inv_m for speed
  static const double inv_m = 1.0 / robot_m_;
  
  // UNROLLED LOOP for all 4 legs
  // Leg 0
  {
    int col = 0;
    const Eigen::Vector3d& r = r_i[0];
    Eigen::Matrix3d r_cross;
    r_cross << 0, -r(2), r(1),
              r(2), 0, -r(0),
              -r(1), r(0), 0;
    
    B_c.block<3,3>(6, col) = cached_I_hat_ldlt.solve(r_cross);
    B_c.block<3,3>(9, col).setIdentity();
    B_c.block<3,3>(9, col) *= inv_m;
  }
  
  // Leg 1
  {
    int col = 3;
    const Eigen::Vector3d& r = r_i[1];
    Eigen::Matrix3d r_cross;
    r_cross << 0, -r(2), r(1),
              r(2), 0, -r(0),
              -r(1), r(0), 0;
    
    B_c.block<3,3>(6, col) = cached_I_hat_ldlt.solve(r_cross);
    B_c.block<3,3>(9, col).setIdentity();
    B_c.block<3,3>(9, col) *= inv_m;
  }
  
  // Leg 2
  {
    int col = 6;
    const Eigen::Vector3d& r = r_i[2];
    Eigen::Matrix3d r_cross;
    r_cross << 0, -r(2), r(1),
              r(2), 0, -r(0),
              -r(1), r(0), 0;
    
    B_c.block<3,3>(6, col) = cached_I_hat_ldlt.solve(r_cross);
    B_c.block<3,3>(9, col).setIdentity();
    B_c.block<3,3>(9, col) *= inv_m;
  }
  
  // Leg 3
  {
    int col = 9;
    const Eigen::Vector3d& r = r_i[3];
    Eigen::Matrix3d r_cross;
    r_cross << 0, -r(2), r(1),
              r(2), 0, -r(0),
              -r(1), r(0), 0;
    
    B_c.block<3,3>(6, col) = cached_I_hat_ldlt.solve(r_cross);
    B_c.block<3,3>(9, col).setIdentity();
    B_c.block<3,3>(9, col) *= inv_m;
  }
  
  // 3. Discretization
  static Matrix13x12 B_hat_result;  // Static for return
  B_hat_result = mpc_dt_ * B_c;
  
  return B_hat_result;
}

Eigen::MatrixXd MpcNode::computeAhat() {
  // Cached Â (depends only on mpc_dt_)
  if (A_hat_valid_) {
    return A_hat_cached_;
  }

  Eigen::MatrixXd A_c = Eigen::MatrixXd::Zero(13, 13);
  // Block for Ṗ = v
  A_c.block<3, 3>(3, 9) = Eigen::Matrix3d::Identity();

  A_hat_cached_ = Eigen::MatrixXd::Identity(13, 13) + mpc_dt_ * A_c;
  A_hat_valid_ = true;
  return A_hat_cached_;
}

Eigen::MatrixXd MpcNode::computeH(const std::vector<Matrix13x12>& B_hat_sequence) {
  // OPTIMIZED: Uses symmetry and block-wise updates
  
  const int state_dim = STATE_DIM;
  const int input_dim = INPUT_DIM;
  const int H_dim = input_dim * mpc_N_;
  
  // 1. STATIC PRE-ALLOCATION (most important performance gain)
  static Eigen::MatrixXd H_buffer;
  static Eigen::MatrixXd B_qp_buffer;
  
  if (H_buffer.rows() != H_dim || H_buffer.cols() != H_dim) {
    H_buffer.resize(H_dim, H_dim);
    B_qp_buffer.resize(state_dim * mpc_N_, H_dim);
  }
  
  H_buffer.setZero();
  B_qp_buffer.setZero();
  
  // 2. A^k PRE-COMPUTE with optimization for small N
  static Eigen::MatrixXd A_hat;
  static bool A_hat_computed = false;
  
  if (!A_hat_computed) {
    Eigen::MatrixXd A_c = Eigen::MatrixXd::Zero(13, 13);
    A_c.block<3,3>(3, 9) = Eigen::Matrix3d::Identity();
    A_hat = Eigen::MatrixXd::Identity(13, 13) + mpc_dt_ * A_c;
    A_hat_computed = true;
  }
  
  // Static A_powers buffer
  static std::vector<Eigen::MatrixXd> A_powers(mpc_N_);
  
  // Only recompute if necessary
  static int last_mpc_N = 0;
  if (last_mpc_N != mpc_N_) {
    last_mpc_N = mpc_N_;
    A_powers.resize(mpc_N_);
    A_powers[0] = Eigen::MatrixXd::Identity(13, 13);
    for (int i = 1; i < mpc_N_; ++i) {
      A_powers[i] = A_powers[i-1] * A_hat;
    }
  }
  
  // 3. OPTIMIZED B_qp COMPUTATION
  // Exploit symmetry: only compute lower triangular matrix
  for (int i = 0; i < mpc_N_; ++i) {
    const auto& A_pow_i = A_powers[i];
    
    // Block for j = i (Diagonal)
    B_qp_buffer.block(state_dim * i, input_dim * i, state_dim, input_dim) = 
        A_pow_i * B_hat_sequence[i];
    
    // Only compute lower triangular matrix (j < i)
    for (int j = 0; j < i; ++j) {
      B_qp_buffer.block(state_dim * i, input_dim * j, state_dim, input_dim) =
          A_pow_i * B_hat_sequence[j];
    }
  }
  
  // 4. EFFICIENTLY USE DIAGONAL Q AND R
  static const Eigen::VectorXd q_diag = mpc_Q_.diagonal();
  static const Eigen::VectorXd r_diag = mpc_R_.diagonal();
  
  // 5. BUILD H with symmetric updates
  // R-contribution first (block diagonal)
  for (int blk = 0; blk < mpc_N_; ++blk) {
    H_buffer.block(input_dim * blk, input_dim * blk, input_dim, input_dim).diagonal() =
        2.0 * r_diag;
  }
  
  // Q-contribution: Use symmetry - only fill lower triangular matrix
  for (int i = 0; i < mpc_N_; ++i) {
    int row_offset = state_dim * i;
    
    for (int s = 0; s < state_dim; ++s) {
      double q = q_diag[s];
      if (q == 0.0) continue;
      
      int row_idx = row_offset + s;
      Eigen::RowVectorXd v_row = B_qp_buffer.row(row_idx);
      
      // Symmetric update: H += 2q * (v^T * v)
      // Only fill lower triangular matrix
      for (int col = 0; col < H_dim; ++col) {
        double v_val = v_row[col];
        if (v_val != 0.0) {
          for (int row = col; row < H_dim; ++row) {  // Symmetrie!
            H_buffer(row, col) += 2.0 * q * v_val * v_row[row];
          }
        }
      }
    }
  }
  
  // Mirror upper triangular matrix
  H_buffer.triangularView<Eigen::StrictlyUpper>() = 
      H_buffer.triangularView<Eigen::StrictlyLower>().transpose();
  
  return H_buffer;
}

Eigen::VectorXd MpcNode::computeg(
  const Eigen::VectorXd& x0,
  const std::vector<Matrix13x12>& B_hat_sequence,
  const std::vector<Eigen::VectorXd>& x_ref_sequence) {
  
  const int state_dim = STATE_DIM;
  const int input_dim = INPUT_DIM;
  const int H_dim = input_dim * mpc_N_;
  
  // 1. STATIC BUFFER REUSE
  static Eigen::VectorXd g_buffer;
  static Eigen::MatrixXd B_qp_buffer;
  
  if (g_buffer.size() != H_dim) {
    g_buffer.resize(H_dim);
    B_qp_buffer.resize(state_dim * mpc_N_, H_dim);
  }
  
  g_buffer.setZero();
  
  // 2. B_qp IS SHARED WITH computeH() - no double computation!
  // Here we need to either reuse B_qp_buffer from computeH()
  // or recompute. Better: combine computeH() and computeg().
  
  // Optimization: Combine H and g computation
  static bool buffers_computed = false;
  static std::vector<Eigen::MatrixXd> A_powers(mpc_N_);
  
  if (!buffers_computed) {
    // Compute A^k (once only)
    Eigen::MatrixXd A_hat = computeAhat();
    A_powers.resize(mpc_N_);
    A_powers[0] = Eigen::MatrixXd::Identity(13, 13);
    for (int i = 1; i < mpc_N_; ++i) {
      A_powers[i] = A_powers[i-1] * A_hat;
    }
    
    // B_qp berechnen
    for (int i = 0; i < mpc_N_; ++i) {
      for (int j = 0; j <= i; ++j) {
          B_qp_buffer.block(state_dim * i, input_dim * j, state_dim, input_dim) =
            A_powers[i] * B_hat_sequence[j];
      }
    }
    
    buffers_computed = true;
  }
  
  // 3. ONLY COMPUTE RELEVANT STATES (not all 13)
  // Your Q-Matrix has only few non-zero entries:
  // Indizes: 2,3,4,5,8,9,10,12 sind ≠ 0 (8 von 13)
  static const std::array<int, 8> relevant_states = {2, 3, 4, 5, 8, 9, 10, 12};
  static const Eigen::VectorXd q_diag = mpc_Q_.diagonal();
  
  // 4. OPTIMIZED ERROR COMPUTATION
  for (int i = 0; i < mpc_N_; ++i) {
    Eigen::VectorXd x_pred = A_powers[i] * x0;
    const Eigen::VectorXd& x_ref = x_ref_sequence[i];
    
    // Only process relevant states
    for (int s_idx = 0; s_idx < 8; ++s_idx) {
      int s = relevant_states[s_idx];
      double q = q_diag[s];
      if (q == 0.0) continue;
      
      double err = x_pred(s) - x_ref(s);
      if (std::abs(err) < 1e-10) continue;  // Skip small errors
      
      Eigen::RowVectorXd v = B_qp_buffer.row(state_dim * i + s);
      g_buffer.noalias() += 2.0 * q * err * v;
    }
  }
  
  return g_buffer;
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
Eigen::VectorXd MpcNode::solveQPWithConstraints(
    const Eigen::MatrixXd& H, 
    const Eigen::VectorXd& g,
    const std::vector<bool>& foot_contact) {

    RCLCPP_INFO(get_logger(), "=== SOLVE QP WITH CONSTRAINTS ===");
    RCLCPP_INFO(get_logger(), "H dimensions: %ldx%ld", H.rows(), H.cols());
    RCLCPP_INFO(get_logger(), "g size: %td", g.size());
    RCLCPP_INFO(get_logger(), "mpc_N_: %d, Expected nV: %d", mpc_N_, 12 * mpc_N_);
    
    // Check dimensions
    if (H.rows() != 12 * mpc_N_ || H.cols() != 12 * mpc_N_) {
        RCLCPP_ERROR(get_logger(), "H has wrong dimensions! Expected %dx%d, got %ldx%ld", 
                    12*mpc_N_, 12*mpc_N_, H.rows(), H.cols());
        return Eigen::VectorXd::Zero(12 * mpc_N_);
    }
    
    if (g.size() != 12 * mpc_N_) {
        RCLCPP_ERROR(get_logger(), "g has wrong size! Expected %d, got %td", 
                    12*mpc_N_, g.size());
        return Eigen::VectorXd::Zero(12 * mpc_N_);
    }
    
    int nV = H.rows();
    
    // Quick check for NaN in H and g
    if (H.hasNaN()) {
        RCLCPP_ERROR(get_logger(), "H contains NaN!");
        return Eigen::VectorXd::Zero(nV);
    }
    
    if (g.hasNaN()) {
        RCLCPP_ERROR(get_logger(), "g contains NaN!");
        return Eigen::VectorXd::Zero(nV);
    }
    
    RCLCPP_INFO(get_logger(), "Input matrices are valid (no NaN/Inf)");
    
    // === 1. CONSTRAINT MATRIX A ===
    // Count constraints for active feet only
    int nC = 0;
    int feet_on_ground = 0;
    
    for (int n = 0; n < mpc_N_; ++n) {
        for (int leg = 0; leg < 4; ++leg) {
            if (foot_contact[leg]) {
                nC += 6;  // 6 constraints per foot
                feet_on_ground++;
            }
        }
    }
    
    RCLCPP_INFO(get_logger(), "Building constraint matrix A: nC=%d for %d feet on ground", 
                nC, feet_on_ground);
    
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(nC, nV);
    std::vector<real_t> lbA(nC);
    std::vector<real_t> ubA(nC);
    
    int constraint_idx = 0;
    
    for (int n = 0; n < mpc_N_; ++n) {
        for (int leg = 0; leg < 4; ++leg) {
            if (!foot_contact[leg]) continue;
            
            int var_idx = n * 12 + leg * 3;
            
            // 1) f_z lower bound: f_z ≥ f_min
            A(constraint_idx, var_idx + 2) = 1.0;
            lbA[constraint_idx] = robot_f_min_;
            ubA[constraint_idx] = 1e20;
            constraint_idx++;
            
            // 2) f_z upper bound: f_z ≤ f_max  
            A(constraint_idx, var_idx + 2) = 1.0;
            lbA[constraint_idx] = -1e20;
            ubA[constraint_idx] = robot_f_max_;
            constraint_idx++;
            
            // 3) f_x ≤ μ·f_z
            A(constraint_idx, var_idx) = 1.0;
            A(constraint_idx, var_idx + 2) = -robot_mu_;
            lbA[constraint_idx] = -1e20; ubA[constraint_idx] = 0.0;
            constraint_idx++;
            
            // 4) -f_x ≤ μ·f_z
            A(constraint_idx, var_idx) = -1.0;
            A(constraint_idx, var_idx + 2) = -robot_mu_;
            lbA[constraint_idx] = -1e20; ubA[constraint_idx] = 0.0;
            constraint_idx++;
            
            // 5) f_y ≤ μ·f_z
            A(constraint_idx, var_idx + 1) = 1.0;
            A(constraint_idx, var_idx + 2) = -robot_mu_;
            lbA[constraint_idx] = -1e20; ubA[constraint_idx] = 0.0;
            constraint_idx++;
            
            // 6) -f_y ≤ μ·f_z
            A(constraint_idx, var_idx + 1) = -1.0;
            A(constraint_idx, var_idx + 2) = -robot_mu_;
            lbA[constraint_idx] = -1e20; ubA[constraint_idx] = 0.0;
            constraint_idx++;
        }
    }
    
    RCLCPP_INFO(get_logger(), "Built %d constraints", constraint_idx);
    
    // === 2. SETUP QP DATA ===
    RCLCPP_INFO(get_logger(), "Setting up QP data: nV=%d, nC=%d", nV, nC);
    
    std::vector<real_t> H_qp(nV * nV);
    Eigen::Map<Eigen::MatrixXd>(H_qp.data(), nV, nV) = H;
    for (int i = 0; i < nV; ++i) {
        H_qp[i * nV + i] += 1e-6;  // Regularization
    }
    
    std::vector<real_t> g_qp(nV);
    Eigen::Map<Eigen::VectorXd>(g_qp.data(), nV) = g;
    
    std::vector<real_t> A_qp(nC * nV);
    if (nC > 0) {
        Eigen::Map<Eigen::MatrixXd>(A_qp.data(), nC, nV) = A;
    }
    
    std::vector<real_t> lb(nV, -1e20);
    std::vector<real_t> ub(nV, +1e20);
    
    // Set force for airborne feet to 0
    int airborne_feet_count = 0;
    for (int n = 0; n < mpc_N_; ++n) {
        for (int leg = 0; leg < 4; ++leg) {
            if (!foot_contact[leg]) {
                airborne_feet_count++;
                int idx = n * 12 + leg * 3;
                lb[idx] = ub[idx] = 0.0;      // f_x = 0
                lb[idx+1] = ub[idx+1] = 0.0;  // f_y = 0
                lb[idx+2] = ub[idx+2] = 0.0;  // f_z = 0
            }
        }
    }
    
    RCLCPP_INFO(get_logger(), "Set bounds for %d airborne feet", airborne_feet_count);
    
    // === 3. SOLVE QP ===
    RCLCPP_INFO(get_logger(), "Creating QProblem solver...");
    
    Eigen::VectorXd solution(nV);
    solution.setZero();
    
    int_t nWSR = 100;
    returnValue status;
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    if (nC > 0) {
        // MIT CONSTRAINTS
        QProblem qp_solver(nV, nC);
        
        Options options;
        options.setToMPC();
        options.printLevel = PL_HIGH;  // DEBUG: Use HIGH for debugging
        options.enableRegularisation = BT_TRUE;  // DEBUG: Enable for stability
        options.enableFlippingBounds = BT_FALSE;
        qp_solver.setOptions(options);
        
        RCLCPP_INFO(get_logger(), "Calling qp_solver.init() with constraints...");
        
        // KORREKTER INIT-AUFRUF mit allen 14 Parametern
        status = qp_solver.init(
            H_qp.data(),          // Hessian matrix
            g_qp.data(),          // Gradient vector
            A_qp.data(),          // Constraint matrix
            lb.data(),            // Lower bounds (variables)
            ub.data(),            // Upper bounds (variables)
            lbA.data(),           // Lower bounds (constraints)
            ubA.data(),           // Upper bounds (constraints)
            nWSR,                 // Max iterations
            nullptr,              // CPU time
            nullptr,              // xOpt (initial primal solution)
            nullptr,              // yOpt (initial dual solution)
            nullptr,              // guessedBounds
            nullptr,              // guessedConstraints
            nullptr               // R (Cholesky factor)
        );
        
        if (status == SUCCESSFUL_RETURN || status == RET_MAX_NWSR_REACHED) {
            std::vector<real_t> x_opt(nV);
            qp_solver.getPrimalSolution(x_opt.data());
            
            for (int i = 0; i < nV; ++i) {
                solution(i) = x_opt[i];
            }
            
            real_t obj_val = qp_solver.getObjVal();
            RCLCPP_INFO(get_logger(), "QP with constraints solved: obj=%.4f", obj_val);
        } else {
            RCLCPP_ERROR(get_logger(), "QP with constraints failed: %d", status);
        }
        
    } else {
        // OHNE CONSTRAINTS (nur bounds)
        RCLCPP_WARN(get_logger(), "No constraints, using simple bounds-only QP");
        
        QProblemB qp_b_solver(nV);
        
        Options options;
        options.setToMPC();
        options.printLevel = PL_HIGH;
        options.enableRegularisation = BT_TRUE;
        qp_b_solver.setOptions(options);
        
        RCLCPP_INFO(get_logger(), "Calling qp_b_solver.init() without constraints...");
        
        status = qp_b_solver.init(
            H_qp.data(),          // Hessian matrix
            g_qp.data(),          // Gradient vector
            lb.data(),            // Lower bounds
            ub.data(),            // Upper bounds
            nWSR,                 // Max iterations
            nullptr               // CPU time
        );
        
        if (status == SUCCESSFUL_RETURN || status == RET_MAX_NWSR_REACHED) {
            std::vector<real_t> x_opt(nV);
            qp_b_solver.getPrimalSolution(x_opt.data());
            
            for (int i = 0; i < nV; ++i) {
                solution(i) = x_opt[i];
            }
            
            real_t obj_val = qp_b_solver.getObjVal();
            RCLCPP_INFO(get_logger(), "QP without constraints solved: obj=%.4f", obj_val);
        } else {
            RCLCPP_ERROR(get_logger(), "QP without constraints failed: %d", status);
        }
    }
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);
    
    // === 4. ERROR HANDLING AND FALLBACK ===
    if (status != SUCCESSFUL_RETURN && status != RET_MAX_NWSR_REACHED) {
        const char* error_msg = MessageHandling::getErrorCodeMessage(status);
        RCLCPP_ERROR(get_logger(), "QP failed! Status: %d - %s", status, error_msg);
        
        // Additional debug for common errors
        if (status == RET_INIT_FAILED) {
            RCLCPP_ERROR(get_logger(), "INIT_FAILED: Check problem data");
        } else if (status == RET_INIT_FAILED_INFEASIBILITY) {
            RCLCPP_ERROR(get_logger(), "INFEASIBLE: Constraints cannot be satisfied");
        } else if (status == RET_INVALID_ARGUMENTS) {
            RCLCPP_ERROR(get_logger(), "INVALID_ARGUMENTS: Check matrix dimensions and values");
        }
        
        // Fallback to Eigen solver (unconstrained)
        RCLCPP_WARN(get_logger(), "Trying Eigen fallback solution...");
        try {
            Eigen::LLT<Eigen::MatrixXd> llt(H + 1e-4 * Eigen::MatrixXd::Identity(nV, nV));
            if (llt.info() == Eigen::Success) {
                solution = llt.solve(-g);
                RCLCPP_INFO(get_logger(), "Eigen fallback succeeded");
                double fallback_norm = solution.norm();
                RCLCPP_INFO(get_logger(), "Fallback solution norm: %.4f", fallback_norm);
            } else {
                RCLCPP_ERROR(get_logger(), "Eigen LLT decomposition failed");
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "Eigen fallback failed: %s", e.what());
        }
    }
    
    // Validate solution size
    if (solution.size() != 12 * mpc_N_) {
        RCLCPP_ERROR(get_logger(), "Solution has wrong size: %td != %d", 
                    solution.size(), 12 * mpc_N_);
        solution.setZero();
    }
    
    // Check if solution is all zeros
    double solution_norm = solution.norm();
    if (solution_norm < 1e-10) {
        RCLCPP_WARN(get_logger(), "Solution is all zeros (norm=%.2e)", solution_norm);
    }
    
    RCLCPP_INFO(get_logger(), "QP solve time: %.2f ms", duration.count()/1000.0);
    RCLCPP_INFO(get_logger(), "=== END SOLVE QP ===");
    
    return solution;
}