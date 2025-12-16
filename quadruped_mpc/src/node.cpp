#include <quadruped_mpc/node.hpp>

MpcNode::MpcNode() : Node("mpc_node") {
  declare_parameter<double>("m", 0.0);
    declare_parameter<double>("g", 9.81);
    declare_parameter<double>("mu", 0.0);
    declare_parameter<double>("f_min", 0.0);
    declare_parameter<double>("f_max", 0.0);

    declare_parameter<std::vector<double>>("I_body", {0.0, 0.0, 0.0});

    robot_m = get_parameter("m").as_double();
    robot_g = get_parameter("g").as_double();
    robot_mu = get_parameter("mu").as_double();
    robot_f_min = get_parameter("f_min").as_double();
    robot_f_max = get_parameter("f_max").as_double();

    robot_I_body = get_parameter("I_body").as_double_array();

    if (robot_I_body.size() != 3) {
      throw std::runtime_error("I_body must have exactly 3 elements");
    }

    RCLCPP_INFO(get_logger(),
      "I_body = [%.2f, %.2f, %.2f]",
      robot_I_body[0], robot_I_body[1], robot_I_body[2]
    );
}
