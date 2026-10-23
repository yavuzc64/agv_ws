import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("bringup"), "config", "roboteq.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Roboteq driver parameter file",
            ),
            Node(
                package="roboteq_driver",
                executable="roboteq_node",
                name="roboteq_driver",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
            ),
        ]
    )
