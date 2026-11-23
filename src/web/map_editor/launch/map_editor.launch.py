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

"""Harita editoru web sunucusunu baslatir; navigasyondan bagimsiz calisir.

Ornek: ros2 launch map_editor map_editor.launch.py port:=8080 maps_dir:=~/agv_ws/maps
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """YAML varsayilanlarini launch argumanlariyla ezerek dugumu baslatir."""
    config = os.path.join(get_package_share_directory('map_editor'), 'config', 'map_editor.yaml')
    arguments = [
        DeclareLaunchArgument('maps_dir', default_value='~/agv_ws/maps',
                              description='Harita kok klasoru'),
        DeclareLaunchArgument('port', default_value='8080', description='HTTP portu'),
        DeclareLaunchArgument('bind_address', default_value='0.0.0.0',
                              description='Dinlenecek adres'),
    ]
    node = Node(
        package='map_editor',
        executable='map_editor',
        name='map_editor',
        output='screen',
        parameters=[config, {
            'maps_dir': LaunchConfiguration('maps_dir'),
            'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
            'bind_address': LaunchConfiguration('bind_address'),
        }],
    )
    return LaunchDescription(arguments + [node])
