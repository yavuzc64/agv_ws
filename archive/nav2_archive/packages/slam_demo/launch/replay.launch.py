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

"""Kayitli oturumu robot hareket etmeden slam_toolbox'tan yeniden gecirir.

Yalnizca ham girdiler oynatilir (/scan, /wheel_odom, /tf_static); canli map -> odom oynatilmaz.
Motor ve sensor acilmaz. Gercek robota karismamasi icin ayri domain sarttir:

    export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    ros2 launch slam_demo replay.launch.py bag:=<oturum>/bag out:=<yeni_oturum>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

REPLAY_DOMAIN = '93'
LOCAL_DISCOVERY = 'LOCALHOST'
PLAY_DELAY_S = 5.0
"""slam_toolbox active olana kadar oynatmayi geciktirir [s]."""
PLAYED_TOPICS = ['/scan', '/wheel_odom', '/tf_static']
RECORDED_TOPICS = [
    '/scan', '/wheel_odom', '/tf', '/tf_static', '/map', '/map_metadata', '/rosout']


def generate_launch_description() -> LaunchDescription:
    """Tekrar dugumlerini kurar.

    Returns:
        Launch tanimi.

    Raises:
        RuntimeError: Ortam gercek robotla ayni domain'de olabilecekse.
    """
    domain = os.environ.get('ROS_DOMAIN_ID')
    discovery = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')
    if domain != REPLAY_DOMAIN or discovery != LOCAL_DISCOVERY:
        raise RuntimeError(
            f'Tekrar robota karismamali: once export ROS_DOMAIN_ID={REPLAY_DOMAIN} '
            f'ROS_AUTOMATIC_DISCOVERY_RANGE={LOCAL_DISCOVERY}')
    localization = os.path.join(
        get_package_share_directory('localization'), 'launch', 'localization.launch.py')
    default_params = os.path.join(
        get_package_share_directory('localization'), 'config', 'slam_toolbox.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Oynatilacak bag klasoru'),
        DeclareLaunchArgument('out', description='Yeni oturum klasoru (var olmamali)'),
        DeclareLaunchArgument(
            'slam_params_file', default_value=default_params,
            description='Denenecek slam_toolbox parametreleri'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization),
            launch_arguments={
                'ekf': 'false',
                'use_sim_time': 'true',
                'slam_params_file': LaunchConfiguration('slam_params_file'),
            }.items()),
        Node(
            package='slam_demo', executable='odom_tf_relay', name='odom_tf_relay',
            output='screen', parameters=[{'use_sim_time': True}]),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '--use-sim-time', '-s', 'mcap',
                 '-o', PathJoinSubstitution([LaunchConfiguration('out'), 'bag']),
                 '--topics', *RECORDED_TOPICS],
            output='log', name='replay_record'),
        TimerAction(period=PLAY_DELAY_S, actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'play', LaunchConfiguration('bag'), '--clock',
                 '--topics', *PLAYED_TOPICS],
            output='screen', name='replay_play')]),
    ])
