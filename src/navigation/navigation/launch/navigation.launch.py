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

"""Tek kat Nav2 yigini: map_server, AMCL, planner, controller, behavior, bt_navigator.

Yalnizca Nav2 acilir; surucu, sensorler ve EKF bu launch'ta YOKTUR (sistem launch'i bringup'tadir,
CONVENTIONS Bolum 9). Beklenen girdiler: /scan, /odometry/filtered, odom -> base_link TF'i.
Nav2 /cmd_vel_topic argumanindaki konuya yazar: robot HAREKET EDER. E-stop elde olmali.

    ros2 launch navigation navigation.launch.py map:=/home/agv/agv_ws/maps/deneme_4.yaml
    ros2 launch navigation navigation.launch.py use_sim_time:=true      # bag oynatirken

Iki lifecycle grubu ayridir: lokalizasyon (map_server, AMCL) ve navigasyon (geri kalani).
Dugumler ayri sureclerde calisir (composition yok); biri olurse digerleri etkilenmez.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REAL_ROBOT_DOMAIN = '42'
DEFAULT_MAP = os.path.expanduser('~/agv_ws/maps/deneme_4.yaml')
BT_FILE = 'navigate_to_pose_forward_only.xml'
RESPAWN_DELAY_S = 2.0   # coken dugum hemen degil 2 sn sonra kalksin: donguda CPU'yu yemesin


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


def _nav2_node(package: str, executable: str, name: str, parameters: list,
               remappings=None) -> Node:
    """Ortak ayarlarla (ekran ciktisi, respawn argumani) bir Nav2 dugumu olusturur.

    Args:
        package: Nav2 paketi.
        executable: Calistirilabilir ad.
        name: Dugum adi (parametre dosyasindaki anahtar).
        parameters: Parametre dosyasi ve ezmeler.
        remappings: Konu yonlendirmeleri (yoksa bos).

    Returns:
        Launch dugumu.
    """
    return Node(
        package=package, executable=executable, name=name, output='screen',
        parameters=parameters, remappings=remappings or [],
        respawn=LaunchConfiguration('respawn'), respawn_delay=RESPAWN_DELAY_S)


def generate_launch_description() -> LaunchDescription:
    """Nav2 dugumlerini ve iki lifecycle yoneticisini kurar.

    Returns:
        Launch tanimi.
    """
    share = get_package_share_directory('navigation')
    params = LaunchConfiguration('params_file')
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    bt_xml = {'default_nav_to_pose_bt_xml': os.path.join(share, 'behavior_trees', BT_FILE)}
    # Hareket komutu veren iki dugum de ayni konuya yazar; mux gelince tek yerden degisir.
    cmd_vel = [('cmd_vel', LaunchConfiguration('cmd_vel_topic'))]
    manager_overrides = {'autostart': LaunchConfiguration('autostart'), **sim_time}

    nodes = [
        _nav2_node('nav2_map_server', 'map_server', 'map_server',
                   [params, {'yaml_filename': LaunchConfiguration('map')}, sim_time]),
        _nav2_node('nav2_amcl', 'amcl', 'amcl', [params, sim_time]),
        _nav2_node('nav2_lifecycle_manager', 'lifecycle_manager', 'lifecycle_manager_localization',
                   [params, manager_overrides]),
        _nav2_node('nav2_planner', 'planner_server', 'planner_server', [params, sim_time]),
        _nav2_node('nav2_controller', 'controller_server', 'controller_server',
                   [params, sim_time], cmd_vel),
        _nav2_node('nav2_behaviors', 'behavior_server', 'behavior_server',
                   [params, sim_time], cmd_vel),
        _nav2_node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator',
                   [params, bt_xml, sim_time]),
        _nav2_node('nav2_lifecycle_manager', 'lifecycle_manager', 'lifecycle_manager_navigation',
                   [params, manager_overrides]),
    ]
    # D455 bulutunu 0 - 1.4 m bandinda LaserScan'a indirir; paket kurulu degilse overhang:=false.
    nodes.append(Node(
        package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan', output='screen',
        parameters=[os.path.join(share, 'config', 'overhang_scan.yaml'), sim_time],
        remappings=[('cloud_in', LaunchConfiguration('points_topic')), ('scan', '/scan_overhang')],
        condition=IfCondition(LaunchConfiguration('overhang'))))
    # twist_mux: manual_drive.launch.py mux:=true ile acilir; Nav2 icin
    # cmd_vel_topic:=/cmd_vel_nav ver
    # TODO(yavuz): kat yoneticisi ve scan kapisi dugumleri (navigation/nodes/), yazilinca buraya
    # TODO(yavuz): keepout filter maske sunucusu ve filter info sunucusu (ayri map_server ornegi)
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=DEFAULT_MAP, description='Harita .yaml yolu'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(share, 'config', 'nav2_params.yaml'),
            description='Nav2 parametre dosyasi'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Bag oynatirken true'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Lifecycle yoneticileri dugumleri kendisi acsin'),
        DeclareLaunchArgument('respawn', default_value='false',
                              description='Coken Nav2 dugumu yeniden baslatilsin (DOGRULANACAK)'),
        DeclareLaunchArgument('overhang', default_value='false',
                              description='D455 yukseklik bandi (pointcloud_to_laserscan)'),
        DeclareLaunchArgument('points_topic', default_value='/camera/camera/depth/color/points',
                              description='D455 nokta bulutu konusu'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel',
                              description='Nav2 hiz komutunun yazildigi konu (Twist)'),
        OpaqueFunction(function=_check_domain),
        *nodes,
    ])
