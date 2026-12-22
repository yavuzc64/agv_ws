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

"""GECICI DEMO, asil haritalama paketi gelince silinecek (docs/DECISION_LOG.md K16).

EKF'li elle haritalama: surucu + kol + lidar + D455 (jiroskop) + EKF + slam_toolbox ve kolun
kare/yuvarlak tusunu slam_toolbox'a baglayan mapping_pause koprusu. odom -> base_link'i EKF,
map -> odom'u slam_toolbox yayinlar. Bag kaydi yapmaz. RViz laptopta acilir:
bringup remote_viewer.launch.py view:=mapping.

    ros2 launch slam_demo ekf_mapping.launch.py
    ros2 launch slam_demo ekf_mapping.launch.py map_update_interval:=5.0

Haritayi launch'i KAPATMADAN once kaydet:
    ros2 run nav2_map_server map_saver_cli -f ~/agv_ws/maps/<ad>
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, SetLaunchConfiguration)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

REAL_ROBOT_DOMAIN = '42'


def _slam_parameters(context) -> list:
    """slam_toolbox ayarini map_update_interval argumaniyla gecici bir dosyaya yazar.

    Args:
        context: Launch baglami.

    Returns:
        slam_params_file'i ayarlayan eylem ve gerekirse domain uyarisi.
    """
    source = os.path.join(
        get_package_share_directory('localization'), 'config', 'slam_toolbox.yaml')
    with open(source) as file:
        content = yaml.safe_load(file)
    interval = float(LaunchConfiguration('map_update_interval').perform(context))
    content['slam_toolbox']['ros__parameters']['map_update_interval'] = interval
    with tempfile.NamedTemporaryFile(
            'w', prefix='ekf_mapping_slam_', suffix='.yaml', delete=False) as file:
        yaml.safe_dump(content, file)
    actions = [SetLaunchConfiguration('slam_params_file', file.name),
               LogInfo(msg=f'slam_toolbox harita yayin periyodu {interval:.1f} s')]
    domain = os.environ.get('ROS_DOMAIN_ID')
    if domain != REAL_ROBOT_DOMAIN:
        actions.append(LogInfo(
            msg=f'UYARI: ROS_DOMAIN_ID={domain}, gercek robot icin {REAL_ROBOT_DOMAIN} olmali.'))
    return actions


def generate_launch_description() -> LaunchDescription:
    """Tam yigini EKF ve slam_toolbox ile, ustune duraklatma koprusunu kurar.

    Returns:
        Launch tanimi.
    """
    full_stack = os.path.join(
        get_package_share_directory('bringup'), 'launch', 'full_stack.launch.py')
    return LaunchDescription([
        # Tarama eslemesi hizli hareketi sevmez; mapping_session ile ayni: 0.30 m/s, turbo yok.
        DeclareLaunchArgument('normal_speed', default_value='0.30', description='Azami hiz [m/s]'),
        DeclareLaunchArgument('boost_factor', default_value='1.0', description='Turbo carpani'),
        DeclareLaunchArgument('gamepad', default_value='true', description='Robota bagli kol'),
        # /map her yayinda tum izgarayi tasir; uzak RViz Wi-Fi'da zorlanirsa buyutulur.
        DeclareLaunchArgument(
            'map_update_interval', default_value='2.0',
            description='slam_toolbox /map yayin periyodu [s]'),
        OpaqueFunction(function=_slam_parameters),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(full_stack),
            launch_arguments={
                'localization': 'true',
                'realsense': 'true',
                'hokuyo': 'true',
                'gamepad': LaunchConfiguration('gamepad'),
                'normal_speed': LaunchConfiguration('normal_speed'),
                'boost_factor': LaunchConfiguration('boost_factor'),
            }.items()),
        Node(package='slam_demo', executable='mapping_pause', name='mapping_pause',
             output='screen'),
    ])
