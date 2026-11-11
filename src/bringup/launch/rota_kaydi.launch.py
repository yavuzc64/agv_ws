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

"""Rota kaydi: kolla surus icin gereken her seyi tek komutla acar ve bag kaydini baslatir.

ROBOT SURULUR (motorlu adim): e-stop elde, hiz tavani normal_speed (0.30 m/s). Ssh ile:

    ros2 launch bringup rota_kaydi.launch.py route_name:=koridor_a
    ros2 launch bringup rota_kaydi.launch.py route_name:=koridor_a gamepad:=true

Acilanlar: surucu ve kumanda (manual_drive), Hokuyo, D455 (dusuk CPU profili), robot modeli,
EKF (/odometry/filtered), harita sunucusu ve AMCL, CPU izleyici ve bag kaydi.

AMCL tf_broadcast:=false ile calisir: konumunu /amcl_pose ve /particle_cloud'a yazar ama
/tf'e map -> odom KOYMAZ. Boylece kayit temiz kalir (S2'de bag oynatilirken canli AMCL ile
cakisma olmaz) ve uzak RViz'de (remote_viewer.launch.py view:=kayit) "2D Pose Estimate" ile
verilen baslangic pozu /initialpose olarak bag'e girer; /amcl_pose canli referans olur.
RViz'in 'map' cercevesini bulabilmesi icin map -> map_view statik baglantisi yayinlanir.
"""
from datetime import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_MAP = os.path.expanduser('~/agv_ws/maps/deneme_5.yaml')
LOG_ROOT = os.path.expanduser('~/agv_ws/test_logs')
MONITOR_INTERVAL_S = 2.0


def _include(package: str, launch_file: str, arguments=None) -> IncludeLaunchDescription:
    """Baska bir paketin launch dosyasini dahil eder.

    Args:
        package: Paket adi.
        launch_file: Paketin launch klasorundeki dosya adi.
        arguments: Dahil edilen launch'a verilen argumanlar.

    Returns:
        Dahil etme eylemi.
    """
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=(arguments or {}).items())


def _localization_nodes() -> list:
    """Harita sunucusu, AMCL ve ikisinin yasam dongusu yoneticisini kurar (map -> odom yayinlamaz).

    Returns:
        Dugum listesi.
    """
    params = os.path.join(get_package_share_directory('navigation'), 'config', 'nav2_params.yaml')
    amcl_overrides = {'tf_broadcast': False}
    manager_overrides = {'autostart': True}
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[params, {'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params, amcl_overrides]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[params, manager_overrides]),
    ]


def _monitor_action(context) -> list:
    """CPU izleyiciyi baslatir (monitor:=true ise); CSV test_logs altina yazilir.

    Args:
        context: Launch baglami.

    Returns:
        Eylem listesi (kapaliysa bos).
    """
    if LaunchConfiguration('monitor').perform(context).lower() not in ('true', '1'):
        return []
    os.makedirs(LOG_ROOT, exist_ok=True)
    route = LaunchConfiguration('route_name').perform(context)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    csv_path = os.path.join(LOG_ROOT, f'cpu_{route}_{stamp}.csv')
    return [ExecuteProcess(
        cmd=['ros2', 'run', 'navigation', 'resource_monitor', '--quiet',
             '--interval', str(MONITOR_INTERVAL_S), '--csv', csv_path],
        output='screen')]


def generate_launch_description() -> LaunchDescription:
    """Rota kaydi icin tum parcalari kurar.

    Returns:
        Launch tanimi.
    """
    realsense_nav = os.path.join(
        get_package_share_directory('realsense_bringup'), 'config', 'realsense_nav.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('route_name', default_value='rota',
                              description='Kayit klasorune eklenen rota adi (bosluksuz)'),
        DeclareLaunchArgument('map', default_value=DEFAULT_MAP,
                              description='AMCL ve uzak RViz icin harita .yaml yolu'),
        DeclareLaunchArgument('gamepad', default_value='false',
                              description='Robot PC\'ye bagli kol (false: laptoptan UDP)'),
        DeclareLaunchArgument('normal_speed', default_value='0.30',
                              description='Tam kolda tekerlek hizi [m/s]; S3 tavani 0.30'),
        DeclareLaunchArgument('boost_factor', default_value='1.0',
                              description='Hizlandirma carpani; kayitta 1.0 (hizlandirma yok)'),
        DeclareLaunchArgument('monitor', default_value='true',
                              description='CPU/RSS izleyici (CSV test_logs altina)'),
        DeclareLaunchArgument('overhang', default_value='true',
                              description='D455 bulutundan /scan_overhang uretilsin mi'),
        _include('bringup', 'manual_drive.launch.py', {
            'odom_tf': 'false', 'gamepad': LaunchConfiguration('gamepad'),
            'normal_speed': LaunchConfiguration('normal_speed'),
            'boost_factor': LaunchConfiguration('boost_factor')}),
        _include('hokuyo_bringup', 'hokuyo.launch.py'),
        _include('realsense_bringup', 'realsense.launch.py', {'config_file': realsense_nav}),
        _include('description', 'description.launch.py', {'rviz': 'false'}),
        _include('localization', 'localization.launch.py', {'slam': 'false'}),
        *_localization_nodes(),
        # AMCL map -> odom yayinlamadigi icin TF'de 'map' cercevesi hic olmaz; RViz sabit cerceve
        # 'map'i bulamayinca haritayi ve poz aracini calistirmaz. map -> map_view yaprak baglantisi
        # cerceveyi var eder; AMCL'nin map -> odom'u ile cakismaz (bag'de zararsiz, S2'de de).
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_frame_anchor', output='log',
             arguments=['--frame-id', 'map', '--child-frame-id', 'map_view']),
        OpaqueFunction(function=_monitor_action),
        _include('navigation', 'record_route.launch.py', {
            'route_name': LaunchConfiguration('route_name'),
            'overhang': LaunchConfiguration('overhang')}),
    ])
