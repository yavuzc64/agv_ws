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

"""Asansore binis senaryosunu acar; autonomy.launch.py calisirken ikinci terminalde kullanilir.

ros2 launch agv_manager elevator_scenario.launch.py
ros2 launch agv_manager elevator_scenario.launch.py params_file:=/baska/yaml
ros2 launch agv_manager elevator_scenario.launch.py scenario:=exit_room   # on odadan cik
ros2 launch agv_manager elevator_scenario.launch.py scenario:=round_trip  # gir, don, cik
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Senaryo dugumunu parametre dosyasiyla tanimlar.

    Returns:
        Launch tanimi.
    """
    default_params = os.path.join(
        get_package_share_directory('agv_manager'), 'config', 'elevator_scenario.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Senaryo parametre dosyasi'),
        DeclareLaunchArgument('scenario', default_value='board',
                              description='board; exit_room: cik; round_trip: gir, don, cik'),
        Node(package='agv_manager', executable='elevator_scenario', name='elevator_scenario',
             output='screen',
             parameters=[LaunchConfiguration('params_file'),
                         {'scenario': LaunchConfiguration('scenario')}]),
    ])
