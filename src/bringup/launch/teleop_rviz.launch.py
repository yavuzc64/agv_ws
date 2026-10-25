"""Elle surus ve RViz birlikte: roboteq_driver + udp_teleop + robot modeli + RViz.

Kumandadan (UDP) surerken robotu odom cercevesinde RViz'de gosterir. Hiz argumanlari
(normal_speed, boost_factor, ivmeler) manual_drive.launch.py'ninkilerdir ve burada da
gecerlidir. sensors:=true lidar ve kamerayi da acar.

    ros2 launch bringup teleop_rviz.launch.py
    ros2 launch bringup teleop_rviz.launch.py sensors:=true normal_speed:=0.3
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(package: str, launch_file: str, arguments=None, condition=None):
    """Baska bir paketin launch dosyasini dahil eder."""
    path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def generate_launch_description() -> LaunchDescription:
    """Surucu, teleop, robot modeli ve RViz'i; istenirse sensorleri kurar."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "camera_model", default_value="d435", description="RealSense modeli: d435 | d455"
            ),
            DeclareLaunchArgument(
                "sensors", default_value="false", description="Lidar ve kamera da acilsin mi"
            ),
            _include("bringup", "manual_drive.launch.py"),
            _include(
                "description",
                "description.launch.py",
                {"rviz": "true", "camera_model": LaunchConfiguration("camera_model")},
            ),
            _include(
                "hokuyo_bringup",
                "hokuyo.launch.py",
                condition=IfCondition(LaunchConfiguration("sensors")),
            ),
            _include(
                "realsense_bringup",
                "realsense.launch.py",
                condition=IfCondition(LaunchConfiguration("sensors")),
            ),
        ]
    )
