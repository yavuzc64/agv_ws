import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # wheel_radius and track_width have one source: description/config/robot.yaml.
    with open(os.path.join(get_package_share_directory("description"), "config", "robot.yaml")) as f:
        geometry = yaml.safe_load(f)["geometry"]
    geometry_params = {
        "wheel_radius": float(geometry["wheel_radius"]),
        "track_width": float(geometry["track_width"]),
    }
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
                parameters=[LaunchConfiguration("params_file"), geometry_params],
            ),
        ]
    )
