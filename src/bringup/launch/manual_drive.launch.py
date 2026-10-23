import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("bringup"), "config")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "roboteq_params",
                default_value=os.path.join(config, "roboteq.yaml"),
                description="Roboteq driver parameter file",
            ),
            DeclareLaunchArgument(
                "teleop_params",
                default_value=os.path.join(config, "udp_teleop.yaml"),
                description="UDP teleop parameter file",
            ),
            Node(
                package="roboteq_driver",
                executable="roboteq_node",
                name="roboteq_driver",
                output="screen",
                parameters=[LaunchConfiguration("roboteq_params")],
            ),
            Node(
                package="udp_teleop",
                executable="udp_teleop_node",
                name="udp_teleop",
                output="screen",
                parameters=[LaunchConfiguration("teleop_params")],
            ),
        ]
    )
