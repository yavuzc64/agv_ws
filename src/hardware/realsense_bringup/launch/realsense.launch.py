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

"""RealSense kamerayi realsense2_camera'nin rs_launch.py'si ile baslatir.

Ayarlarin tamami config/realsense.yaml'dadir; D435'ten D455i'ye geciste yalnizca o dosya
degisir. Kullanim:
    ros2 launch realsense_bringup realsense.launch.py
    ros2 launch realsense_bringup realsense.launch.py config_file:=/yol/ozel.yaml

Kamera adi (camera_name) description/config/robot.yaml'daki camera.name'den alinir.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml


def generate_launch_description() -> LaunchDescription:
    """Rs_launch.py'yi bu paketin yaml dosyasiyla cagirir.

    rs_launch.py taniyamadigi launch argumanlari icin uyari bastigindan burada yalnizca
    config_file ve camera_name argumanlari verilir.

    Returns:
        Launch tanimi.
    """
    default_config = os.path.join(
        get_package_share_directory('realsense_bringup'), 'config', 'realsense.yaml')
    rs_launch = os.path.join(
        get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
    robot_file = os.path.join(
        get_package_share_directory('description'), 'config', 'robot.yaml')
    with open(robot_file) as f:
        camera_name = yaml.safe_load(f)['camera']['name']
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=default_config,
            description='realsense2_camera ayar dosyasi'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs_launch),
            launch_arguments={
                'config_file': LaunchConfiguration('config_file'),
                'camera_name': camera_name,
            }.items(),
        ),
    ])
