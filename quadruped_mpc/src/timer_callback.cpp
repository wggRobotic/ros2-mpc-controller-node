#include <quadruped_mpc/node.hpp>

void MpcNode::mpcTimerCallback() {
    RCLCPP_INFO(get_logger(), "=== MPC TIMER CALLBACK ===");
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // Pre-allocate foot contact pattern
    static std::vector<bool> foot_contact = {true, true, true, true};
    
    try {
        RCLCPP_INFO(get_logger(), "Iteration %d", iteration_count_);
        
        // === 2. REFERENCE GENERATION ===
        RCLCPP_INFO(get_logger(), "Generating reference trajectory...");
        
        std::vector<Eigen::VectorXd> x_ref_sequence;
        std::vector<Matrix13x12> B_hat_sequence;
        
        double yaw_integrated = this->yaw;
        double x_integrated = this->odometry_data_->pose.pose.position.x;
        double y_integrated = this->odometry_data_->pose.pose.position.y;
        
        RCLCPP_INFO(get_logger(), "Starting from: yaw=%.3f, x=%.3f, y=%.3f", 
                   yaw_integrated, x_integrated, y_integrated);
        
        for (int n = 0; n < mpc_N_; ++n) {
            // Build reference
            Eigen::VectorXd x_ref = Eigen::VectorXd::Zero(13);
            x_ref(2) = yaw_integrated;
            x_ref(3) = x_integrated;
            x_ref(4) = y_integrated;
            x_ref(5) = 0.4;
            x_ref(8) = this->twist_data_->angular.z;
            x_ref(9) = this->twist_data_->linear.x;
            x_ref(10) = this->twist_data_->linear.y;
            x_ref(12) = robot_g_;
            
            x_ref_sequence.push_back(x_ref);
            
            // Compute B_hat
            static const std::array<Eigen::Vector3d, 4> r_i_body = {
                Eigen::Vector3d(0.3, 0.2, -0.4),
                Eigen::Vector3d(0.3, -0.2, -0.4),
                Eigen::Vector3d(-0.3, 0.2, -0.4),
                Eigen::Vector3d(-0.3, -0.2, -0.4)
            };
            
            std::array<Eigen::Vector3d, 4> r_i_world;
            double cos_yaw = std::cos(yaw_integrated);
            double sin_yaw = std::sin(yaw_integrated);
            
            for (int leg = 0; leg < 4; ++leg) {
                r_i_world[leg] = Eigen::Vector3d(
                    cos_yaw * r_i_body[leg].x() - sin_yaw * r_i_body[leg].y(),
                    sin_yaw * r_i_body[leg].x() + cos_yaw * r_i_body[leg].y(),
                    r_i_body[leg].z()
                );
            }
            
            Matrix13x12 B_hat = computeBhat(yaw_integrated, r_i_world);
            B_hat_sequence.push_back(B_hat);
            
            // Update for next timestep
            yaw_integrated += this->twist_data_->angular.z * mpc_dt_;
            double vx_world = cos_yaw * this->twist_data_->linear.x - 
                            sin_yaw * this->twist_data_->linear.y;
            double vy_world = sin_yaw * this->twist_data_->linear.x + 
                            cos_yaw * this->twist_data_->linear.y;
            x_integrated += vx_world * mpc_dt_;
            y_integrated += vy_world * mpc_dt_;
        }
        
        RCLCPP_INFO(get_logger(), "Generated %td references", x_ref_sequence.size());
        
        // === 3. CURRENT STATE ===
        RCLCPP_INFO(get_logger(), "Building current state...");
        
        Eigen::VectorXd x_current = Eigen::VectorXd::Zero(13);
        x_current(2) = this->yaw;
        x_current(5) = 0.4;
        x_current(9) = this->odometry_data_->twist.twist.linear.x;
        x_current(10) = this->odometry_data_->twist.twist.linear.y;
        x_current(12) = robot_g_;
        
        RCLCPP_INFO(get_logger(), "Current state: yaw=%.3f, vx=%.3f, vy=%.3f",
                   x_current(2), x_current(9), x_current(10));
        
        // === 4. BUILD AND SOLVE QP ===
        RCLCPP_INFO(get_logger(), "Computing H and g...");
        
        Eigen::MatrixXd H = computeH(B_hat_sequence);
        Eigen::VectorXd g = computeg(x_current, B_hat_sequence, x_ref_sequence);
        
        RCLCPP_INFO(get_logger(), "H: %dx%d, g: %td", 
                   H.rows(), H.cols(), g.size());
        
        // Quick sanity check
        if (H.rows() == 0 || H.cols() == 0) {
            RCLCPP_ERROR(get_logger(), "H is empty!");
            return;
        }
        
        if (g.size() == 0) {
            RCLCPP_ERROR(get_logger(), "g is empty!");
            return;
        }
        
        RCLCPP_INFO(get_logger(), "Solving QP with constraints...");
        Eigen::VectorXd U_opt = solveQPWithConstraints(H, g, foot_contact);
        
        RCLCPP_INFO(get_logger(), "Got solution of size %td", U_opt.size());
        
        // === 5. PUBLISH FORCES ===
        if (U_opt.size() >= 12) {
            Eigen::Map<Eigen::Matrix<double, 3, 4>> forces(U_opt.data());
            publishForces(forces);
            RCLCPP_INFO(get_logger(), "Published forces");
        } else {
            RCLCPP_ERROR(get_logger(), "Solution too small: %td < 12", U_opt.size());
        }
        
        iteration_count_++;
        
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
            end_time - start_time);
        
        RCLCPP_INFO(get_logger(), "MPC iteration complete: %.2f ms", duration.count()/1000.0);
        
    } catch (const std::exception &e) {
        RCLCPP_ERROR(get_logger(), "MPC error: %s", e.what());
    }
}