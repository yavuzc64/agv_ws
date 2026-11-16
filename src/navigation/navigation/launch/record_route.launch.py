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

"""Rota kaydi: S2'de bag uzerinde AMCL ve costmap ayari icin gereken konulari kaydeder.

Yalniz kayit yapar, motora komut vermez; rotayi kolla surmek kullanicinin isidir (motorlu adim,
her kosu ayri onayla). Tam nokta bulutu kaydedilmez: yerine /scan_overhang kaydedilir; bunu
overhang:=true (varsayilan) ile bu launch'in kendisi uretir, Nav2 acilmaz. Nav2 (AMCL) acik
olursa /tf'e map -> odom girer ve S2'de bag oynatilirken canli AMCL ile cakisir; kayitta Nav2
acma. Bag 60 sn'lik parcalara bolunur ve zstd ile sikistirilir.

    ros2 launch navigation record_route.launch.py route_name:=koridor_a
    ros2 launch navigation record_route.launch.py route_name:=koridor_a overhang:=false
    ros2 launch navigation record_route.launch.py route_name:=koridor_a topics:='/scan /tf'

Cikti: ~/agv_ws/test_logs/route_<ad>_<tarih_saat>/ (test_logs git'te yoktur).
"""
from datetime import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REAL_ROBOT_DOMAIN = '42'
# archive/nav2_archive/docs/TEK_KAT_YOL_HARITASI.md S1 madde 4 listesi
# + /initialpose (RViz'de verilen baslangic ve
# bitis pozu) ve /amcl_pose (rota_kaydi.launch.py'deki canli AMCL, S2'de karsilastirma referansi)
DEFAULT_TOPICS = ('/scan /scan_overhang /odometry/filtered /wheel_odom /tf /tf_static '
                  '/cmd_vel /diagnostics /initialpose /amcl_pose')
OUTPUT_ROOT = '~/agv_ws/test_logs'
# 60 sn: bir parcanin bozulmasi tum kaydi goturmesin, S2'de parca parca oynatmak kolay olsun
MAX_BAG_DURATION_S = 60


def _record_actions(context) -> list:
    """Cikti klasorunu hazirlar ve ros2 bag record eylemini olusturur.

    Args:
        context: Launch baglami.

    Returns:
        Uyari (gerekirse) ve kayit eylemlerinin listesi.
    """
    actions = []
    domain = os.environ.get('ROS_DOMAIN_ID')
    if domain != REAL_ROBOT_DOMAIN:
        actions.append(LogInfo(
            msg=f'UYARI: ROS_DOMAIN_ID={domain}, gercek robot icin {REAL_ROBOT_DOMAIN} olmali.'))
    route_name = LaunchConfiguration('route_name').perform(context)
    topics = LaunchConfiguration('topics').perform(context).split()
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    output = os.path.join(os.path.expanduser(OUTPUT_ROOT), f'route_{route_name}_{stamp}')
    actions.append(LogInfo(msg=f'Kayit klasoru: {output}'))
    actions.append(ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '--output', output,
             '--max-bag-duration', str(MAX_BAG_DURATION_S),
             '--compression-mode', 'file', '--compression-format', 'zstd', '--topics', *topics],
        output='screen'))
    return actions


def generate_launch_description() -> LaunchDescription:
    """Rota kaydi launch tanimini olusturur.

    Returns:
        Launch tanimi.
    """
    return LaunchDescription([
        DeclareLaunchArgument(
            'route_name', default_value='rota',
            description='Klasor adina eklenen rota adi (bosluksuz)'),
        DeclareLaunchArgument(
            'topics', default_value=DEFAULT_TOPICS,
            description='Bosluklarla ayrilmis kaydedilecek konular'),
        DeclareLaunchArgument(
            'overhang', default_value='true',
            description='D455 bulutundan /scan_overhang uretilsin mi (kamera acik olmali)'),
        DeclareLaunchArgument(
            'points_topic', default_value='/camera/camera/depth/color/points',
            description='overhang icin kullanilan nokta bulutu konusu'),
        Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan', output='screen',
            parameters=[os.path.join(
                get_package_share_directory('navigation'), 'config', 'overhang_scan.yaml')],
            remappings=[('cloud_in', LaunchConfiguration('points_topic')),
                        ('scan', '/scan_overhang')],
            condition=IfCondition(LaunchConfiguration('overhang'))),
        OpaqueFunction(function=_record_actions),
    ])
