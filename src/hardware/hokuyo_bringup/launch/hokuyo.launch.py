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

"""Hokuyo lidari urg_node ile baslatir; govde noktalari atilmis /scan yayinlar.

urg_node /scan_raw yayinlar, laser_filters govde kutusundaki noktalari NaN yapip /scan verir.
body_filter:=false: filtre acilmaz, urg_node dogrudan /scan yayinlar.

Kullanim:
    ros2 launch hokuyo_bringup hokuyo.launch.py
    ros2 launch hokuyo_bringup hokuyo.launch.py params_file:=/yol/ozel.yaml

Cerceve adi (laser_frame_id) ve govde olculeri description/config/robot.yaml'dan alinir.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


# Govde maskesinin on kenara eklenen payi [m]. 0.10 denendi (2026-12-22) ve geri alindi: duvar
# maskenin icine girince gorunmez oldu, robot zeminde duvara surtunerek ilerledi (bag v2, 777-781 s).
FRONT_EXTRA_M = 0.0


def body_box(robot: dict, front_extra_m: float = 0.0) -> dict:
    """Govde dikdortgenini lidar cercevesine cevirir; boylece filtre TF beklemez.

    Args:
        robot: robot.yaml icerigi (geometry ve lidar).
        front_extra_m: Kutunun on kenarina eklenen pay [m]; govde kenarindaki yansima ve kalinti
            noktalari icin.

    Returns:
        LaserScanBoxFilter parametreleri.

    Raises:
        ValueError: Lidar yaw ya da pitch sifir degilse (kutu eksenlere hizali kalmaz).
    """
    lidar, geometry = robot['lidar'], robot['geometry']
    if lidar['yaw'] or lidar['pitch']:
        raise ValueError('govde filtresi lidar yaw/pitch = 0 varsayar')
    half_length_m = geometry['body_length'] / 2.0
    half_width_m = geometry['body_width'] / 2.0
    # Ters montaj (roll = pi) y eksenini cevirir.
    side = math.copysign(1.0, math.cos(lidar['roll']))
    center_y_m = -side * lidar['y']
    return {
        'box_frame': lidar['frame'],
        'min_x': -half_length_m - lidar['x'], 'max_x': half_length_m - lidar['x'] + front_extra_m,
        'min_y': center_y_m - half_width_m, 'max_y': center_y_m + half_width_m,
        'min_z': -1.0, 'max_z': 1.0,
    }


def generate_launch_description() -> LaunchDescription:
    """Urg_node dugumunu config/hokuyo.yaml parametreleri ve robot.yaml cerceve adiyla kurar.

    Returns:
        Launch tanimi.
    """
    default_params = os.path.join(
        get_package_share_directory('hokuyo_bringup'), 'config', 'hokuyo.yaml')
    robot_file = os.path.join(
        get_package_share_directory('description'), 'config', 'robot.yaml')
    with open(robot_file) as f:
        robot = yaml.safe_load(f)
    laser_frame = robot['lidar']['frame']
    use_filter = LaunchConfiguration('body_filter')
    urg_parameters = [LaunchConfiguration('params_file'), {'laser_frame_id': laser_frame}]
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params, description='urg_node parametre dosyasi'),
        DeclareLaunchArgument(
            'body_filter', default_value='true', description='Govde noktalarini taramadan at'),
        Node(
            package='urg_node', executable='urg_node_driver', name='urg_node', output='screen',
            parameters=urg_parameters, remappings=[('scan', 'scan_raw')],
            condition=IfCondition(use_filter),
        ),
        Node(
            package='urg_node', executable='urg_node_driver', name='urg_node', output='screen',
            parameters=urg_parameters, condition=UnlessCondition(use_filter),
        ),
        Node(
            package='laser_filters', executable='scan_to_scan_filter_chain',
            name='scan_body_filter', output='screen',
            parameters=[{'filter1': {
                'name': 'body', 'type': 'laser_filters/LaserScanBoxFilter',
                'params': body_box(robot, FRONT_EXTRA_M)}}],
            remappings=[('scan', 'scan_raw'), ('scan_filtered', 'scan')],
            condition=IfCondition(use_filter),
        ),
    ])
