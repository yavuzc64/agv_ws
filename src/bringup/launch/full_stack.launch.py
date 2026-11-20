"""Robot tarafi tam yigin: elle surus + robot modeli + Hokuyo + RealSense, ekransiz (RViz yok).

RViz uzaktaki laptopta remote_viewer.launch.py ile acilir. Hiz argumanlari (normal_speed,
boost_factor, ivmeler) manual_drive.launch.py'ninkilerdir; komut satirindan verilirse oraya gecer.
localization:=true EKF ve slam_toolbox'i acar (odom -> base_link'i surucu degil EKF yayinlar);
bunun icin hokuyo ve realsense de acik olmalidir.

    ros2 launch bringup full_stack.launch.py
    ros2 launch bringup full_stack.launch.py realsense:=false gamepad:=false
    ros2 launch bringup full_stack.launch.py localization:=true normal_speed:=0.4
    ros2 launch bringup full_stack.launch.py localization:=true resume:=latest  # eski kayittan devam
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def _include(package: str, launch_file: str, arguments=None, condition=None):
    """Baska bir paketin launch dosyasini dahil eder."""
    path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def generate_launch_description() -> LaunchDescription:
    """Surucu, teleop, robot modeli ve istege bagli sensorleri kurar.

    Returns:
        Launch tanimi.
    """
    localization = LaunchConfiguration("localization")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gamepad", default_value="true", description="Robota bagli kol okunsun mu"
            ),
            DeclareLaunchArgument(
                "hokuyo", default_value="true", description="Hokuyo lidar acilsin mi"
            ),
            DeclareLaunchArgument(
                "realsense", default_value="true", description="RealSense kamera acilsin mi"
            ),
            DeclareLaunchArgument(
                "localization",
                default_value="false",
                description="EKF + slam_toolbox acilsin mi (odom -> base_link'i EKF yayinlar)",
            ),
            DeclareLaunchArgument(
                "resume",
                default_value="",
                description="localization: latest veya uzantisiz pose graph yolu; bos = yeni harita",
            ),
            DeclareLaunchArgument(
                "save_interval",
                default_value="60.0",
                description="localization: harita aralikli kayit periyodu [s]",
            ),
            _include(
                "bringup",
                "manual_drive.launch.py",
                {
                    "gamepad": LaunchConfiguration("gamepad"),
                    "odom_tf": PythonExpression(
                        ["'false' if '", localization, "' == 'true' else 'true'"]
                    ),
                },
            ),
            _include("description", "description.launch.py", {"rviz": "false"}),
            _include(
                "localization",
                "localization.launch.py",
                {
                    "resume": LaunchConfiguration("resume"),
                    "save_interval": LaunchConfiguration("save_interval"),
                },
                condition=IfCondition(localization),
            ),
            _include(
                "hokuyo_bringup",
                "hokuyo.launch.py",
                condition=IfCondition(LaunchConfiguration("hokuyo")),
            ),
            _include(
                "realsense_bringup",
                "realsense.launch.py",
                condition=IfCondition(LaunchConfiguration("realsense")),
            ),
        ]
    )
