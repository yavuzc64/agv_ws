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

"""Hokuyo lidari urg_node ile baslatir; /scan yayinlar.

Kullanim:
    ros2 launch hokuyo_bringup hokuyo.launch.py
    ros2 launch hokuyo_bringup hokuyo.launch.py params_file:=/yol/ozel.yaml

Cerceve adi (laser_frame_id) description/config/robot.yaml'daki lidar.frame'den alinir.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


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
        laser_frame = yaml.safe_load(f)['lidar']['frame']
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params, description='urg_node parametre dosyasi'),
        Node(
            package='urg_node',
            executable='urg_node_driver',
            name='urg_node',
            output='screen',
            parameters=[LaunchConfiguration('params_file'), {'laser_frame_id': laser_frame}],
        ),
    ])
