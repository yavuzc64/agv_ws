# Copyright 2026 agv
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""GECICI DEMO, asil Nav2 paketi gelince silinecek (docs/DECISION_LOG.md K16).

Hazir haritada AMCL konumlama + Nav2 gezinme. Robot tarafi: surucu + lidar + D455 + EKF
(slam_toolbox KAPALI, map -> odom'u AMCL yayinlar). Nav2 /cmd_vel'e DOGRUDAN yazar: robot
HAREKET EDER.
Baslangic poz RViz'den (2D Pose Estimate), hedef RViz'den (2D Goal Pose) verilir. Kol varsayilan
kapali; acilirsa kol ve Nav2 ayni /cmd_vel'e yazar ve karisir. E-stop elde olmali.

    ros2 launch slam_demo nav2_demo.launch.py
    ros2 launch slam_demo nav2_demo.launch.py map:=/home/agv/agv_ws/maps/deneme_4.yaml
    ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
        "{goal: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}}}, use_start: false}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REAL_ROBOT_DOMAIN = '42'
DEFAULT_MAP = os.path.expanduser('~/agv_ws/maps/deneme_4.yaml')
TELEOP_PARAMS = os.path.join(
    get_package_share_directory('slam_demo'), 'config', 'udp_teleop_nav.yaml')
LIFECYCLE_NODES = ['map_server', 'amcl', 'planner_server', 'controller_server', 'behavior_server',
                   'bt_navigator']


def _check_domain(context) -> list:
    """ROS_DOMAIN_ID gercek robotunkinden farkliysa uyari basar.

    Args:
        context: Launch baglami.

    Returns:
        Uyari eylemi listesi (bos olabilir).
    """
    domain = os.environ.get('ROS_DOMAIN_ID')
    if domain == REAL_ROBOT_DOMAIN:
        return []
    return [LogInfo(
        msg=f'UYARI: ROS_DOMAIN_ID={domain}, gercek robot icin {REAL_ROBOT_DOMAIN} olmali.')]


def _include(package: str, launch_file: str, arguments=None) -> IncludeLaunchDescription:
    """Baska bir paketin launch dosyasini dahil eder."""
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=(arguments or {}).items())


def generate_launch_description() -> LaunchDescription:
    """Robot yigini (slam'siz) ile map_server, AMCL ve planner_server'i kurar.

    Returns:
        Launch tanimi.
    """
    params = os.path.join(get_package_share_directory('slam_demo'), 'config', 'nav2_params.yaml')
    nav2_nodes = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[{'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[params]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[params]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_nav2', output='screen',
             parameters=[{'autostart': True, 'node_names': LIFECYCLE_NODES}]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=DEFAULT_MAP, description='Harita .yaml yolu'),
        # Hiz haritalamadakiyle ayni (0.30 m/s, turbo yok).
        DeclareLaunchArgument('normal_speed', default_value='0.30', description='Azami hiz [m/s]'),
        DeclareLaunchArgument('boost_factor', default_value='1.0', description='Turbo carpani'),
        DeclareLaunchArgument('gamepad', default_value='false', description='Robota bagli kol'),
        OpaqueFunction(function=_check_domain),
        _include('bringup', 'manual_drive.launch.py', {
            'gamepad': LaunchConfiguration('gamepad'),
            'normal_speed': LaunchConfiguration('normal_speed'),
            'boost_factor': LaunchConfiguration('boost_factor'),
            'odom_tf': 'false',  # odom -> base_link'i EKF yayinlar
            # Nav2 de /cmd_vel yayinlar; teleopun bosta sifir yayini onunla cakisir.
            'teleop_params': TELEOP_PARAMS,
        }),
        _include('description', 'description.launch.py', {'rviz': 'false'}),
        _include('localization', 'localization.launch.py', {'slam': 'false'}),
        _include('hokuyo_bringup', 'hokuyo.launch.py'),
        _include('realsense_bringup', 'realsense.launch.py'),
        # AMCL poz alana kadar map -> odom yayinlamaz; TF'de 'map' hic olmayinca uzak RViz haritayi
        # cizmez ve 2D Pose Estimate robota gitmez. map -> map_view yaprak baglantisi cerceveyi
        # var eder, AMCL'nin map -> odom'u ile cakismaz (bringup rota_kaydi.launch.py ile ayni).
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_frame_anchor', output='log',
             arguments=['--frame-id', 'map', '--child-frame-id', 'map_view']),
        *nav2_nodes,
    ])
