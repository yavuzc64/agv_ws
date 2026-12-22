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

"""Rota kaydi: bag uzerinde lokalizasyon ve yerel planlayici ayari icin gereken konulari kaydeder.

Yalniz kayit yapar, motora komut vermez; rotayi kolla ya da navigasyonla surmek ayrica onaylanir.
Konu listesi tasarim belgesi 10'daki saha kaydi listesidir: komut zinciri (/cmd_vel_nav,
/cmd_vel_auto, /cmd_vel), ham ve EKF odometrisi, IMU, ozel dugumlerin durum konulari. Henuz
yayinlanmayan konular kayda baglanti kurulunca katilir. Bag 60 sn'lik parcalara bolunur ve zstd ile
sikistirilir.

    ros2 launch navigation record_route.launch.py route_name:=koridor_a
    ros2 launch navigation record_route.launch.py route_name:=koridor_a topics:='/scan /tf'

Cikti: ~/agv_ws/test_logs/route_<ad>_<tarih_saat>/ (test_logs git'te yoktur).
"""
from datetime import datetime
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

REAL_ROBOT_DOMAIN = '42'
# Tasarim belgesi 10 (saha kaydi) + /initialpose ve /amcl_pose (lokalizasyon referansi).
DEFAULT_TOPICS = ('/scan /odometry/filtered /wheel_odom /imu/yaw_rate /camera/camera/imu '
                  '/tf /tf_static /cmd_vel_nav /cmd_vel_recovery /cmd_vel_auto /cmd_vel_teleop '
                  '/cmd_vel /plan /agv_manager/active_path '
                  '/diagnostics /initialpose /amcl_pose /speed_limit '
                  '/agv_collision_monitor/state /motion_health /agv_local_planner/debug '
                  '/agv_manager/state /wheel_odom/adaptive /odom_hold /odom_offline')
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
        OpaqueFunction(function=_record_actions),
    ])
