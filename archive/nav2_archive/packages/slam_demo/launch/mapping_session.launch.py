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

"""Saha oturumu: elle surus, lidar, slam_toolbox, kayit ve kaynak olcumu.

Yalnizca lidar ve tekerlek odometrisi kullanilir: RealSense ve EKF acilmaz, odom -> base_link'i
surucu yayinlar. Motorlar kolla surulur. Haritalama icin hiz varsayilan olarak dusuktur.

    ros2 launch slam_demo mapping_session.launch.py session:=S3

Cikti: test_logs/slam_demo/<tarih>_<session>_<n>/ (bag, resources.csv).
Kapatmadan once: ros2 run slam_demo slam_demo save <session>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from slam_demo.session import logs_root, next_session_dir

BAG_TOPICS = [
    '/scan', '/wheel_odom', '/tf', '/tf_static', '/joint_states', '/cmd_vel', '/diagnostics',
    '/map', '/map_metadata', '/rosout',
]
REAL_ROBOT_DOMAIN = '42'


def _include(package: str, launch_file: str, arguments: dict) -> IncludeLaunchDescription:
    """Baska bir paketin launch dosyasini dahil eder.

    Args:
        package: Paket adi.
        launch_file: launch/ altindaki dosya adi.
        arguments: Launch argumanlari.

    Returns:
        Dahil etme eylemi.
    """
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def _start_recording(context) -> list:
    """Oturum klasorunu acar; bag kaydini ve kaynak olcumunu baslatir.

    Args:
        context: Launch baglami.

    Returns:
        Baslatilacak eylemler.
    """
    name = LaunchConfiguration('session').perform(context)
    session_dir = next_session_dir(logs_root(), name)
    session_dir.mkdir(parents=True)
    actions = [LogInfo(msg=f'Oturum klasoru: {session_dir}')]
    domain = os.environ.get('ROS_DOMAIN_ID')
    if domain != REAL_ROBOT_DOMAIN:
        actions.append(LogInfo(
            msg=f'UYARI: ROS_DOMAIN_ID={domain}, gercek robot icin {REAL_ROBOT_DOMAIN} olmali.'))
    actions.append(ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(session_dir / 'bag'),
             '--topics', *BAG_TOPICS],
        output='log', name='session_bag'))
    actions.append(ExecuteProcess(
        cmd=['ros2', 'run', 'slam_demo', 'slam_demo', 'monitor',
             '--out', str(session_dir / 'resources.csv')],
        output='log', name='session_monitor'))
    return actions


def generate_launch_description() -> LaunchDescription:
    """Oturum dugumlerini kurar.

    Returns:
        Launch tanimi.
    """
    return LaunchDescription([
        DeclareLaunchArgument('session', description='Senaryo adi: S0, S1, S2, S3, S4'),
        # Tarama eslemesi hizli hareketi sevmez; turbo kapali (0.30 m/s, donus 1.12 rad/s).
        DeclareLaunchArgument('normal_speed', default_value='0.30', description='Azami hiz [m/s]'),
        DeclareLaunchArgument('boost_factor', default_value='1.0', description='Turbo carpani'),
        DeclareLaunchArgument('gamepad', default_value='true', description='Robota bagli kol'),
        _include('bringup', 'full_stack.launch.py', {
            'localization': 'false',
            'realsense': 'false',
            'gamepad': LaunchConfiguration('gamepad'),
            'normal_speed': LaunchConfiguration('normal_speed'),
            'boost_factor': LaunchConfiguration('boost_factor'),
        }),
        _include('localization', 'localization.launch.py', {'ekf': 'false'}),
        OpaqueFunction(function=_start_recording),
    ])
