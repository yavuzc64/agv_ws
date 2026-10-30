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

"""Konum kestirimi: EKF ile odom -> base_link, slam_toolbox ile map -> odom.

EKF girisleri: tekerlek odometrisi ve D455 jiroskobu. Lidar yalnizca slam_toolbox'a girer.

Kullanim:
    ros2 launch localization localization.launch.py
    ros2 launch localization localization.launch.py slam:=false

Onkosul: sensorler (hokuyo, realsense) ve robot modeli (description) ayrica calismali; surucu
odom -> base_link'i yayinlamamali (bringup manual_drive odom_tf:=false).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """EKF ve slam_toolbox dugumlerini kurar.

    Returns:
        Launch tanimi.
    """
    config = os.path.join(get_package_share_directory('localization'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument(
            'slam', default_value='true', description='slam_toolbox map -> odom yayinlasin mi'),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[os.path.join(config, 'ekf.yaml')],
        ),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[os.path.join(config, 'slam_toolbox.yaml')],
            condition=IfCondition(LaunchConfiguration('slam')),
        ),
    ])
