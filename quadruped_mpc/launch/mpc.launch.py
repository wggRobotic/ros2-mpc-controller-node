from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory("quadruped_mpc"),
        "config",
        "robot_params.yaml"
    )
    
    mpc_node = Node(
        package="quadruped_mpc",
        executable="mpc",
        name="mpc_node",
        output="screen",

        parameters=[
            config_file,
        ]
    )
    
    return LaunchDescription([
        mpc_node
    ])

