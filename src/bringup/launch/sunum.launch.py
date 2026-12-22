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

"""Sunum: tum sensorler ve RViz tek komutla; robotu SURMEZ (sensor calisirlik gosterimi).

Acilanlar: robot modeli (TF), Hokuyo lidar (/scan), D455 (renk, derinlik, nokta bulutu, IMU),
Roboteq surucusu (yalnizca enkoder: /wheel_odom, tekerlek eklemleri) ve RViz. Surucu hiz komutu
almadigi icin sifir hiz tutar; tekerlekleri elle itmek istenirse encoders:=false verilir ve
enkoder gosterilmez. Kumanda (udp_teleop) ve Nav2 BU launch'ta YOKTUR.

    ros2 launch bringup sunum.launch.py
    ros2 launch bringup sunum.launch.py ekf:=true            # + EKF (enkoder + D455 gyro)
    ros2 launch bringup sunum.launch.py lidar:=false         # bir sensoru kapat
    ros2 launch bringup sunum.launch.py realsense_config:=<yol>/realsense_imu.yaml

IMU RViz'de gosterilemez (varsayilan RViz'de IMU ekrani yok, D455 yonelim de yayinlamaz);
ekf:=true ile gyro etkisi EKF odometrisinin yaw'inda gorunur, ham deger icin
ros2 topic echo /camera/camera/imu.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _include(package: str, launch_file: str, arguments=None, condition=None):
    """Baska bir paketin launch dosyasini dahil eder.

    Args:
        package: Paket adi.
        launch_file: Paketin launch klasorundeki dosya adi.
        arguments: Dahil edilen launch'a verilen argumanlar.
        condition: Dahil etme kosulu.

    Returns:
        Dahil etme eylemi.
    """
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(arguments or {}).items(),
        condition=condition)


def _flag(name: str) -> IfCondition:
    """Bir boolean launch argumanina bagli kosul uretir.

    Args:
        name: Launch argumani adi.

    Returns:
        Arguman 'true' ise saglanan kosul.
    """
    return IfCondition(LaunchConfiguration(name))


def _roboteq_node() -> Node:
    """Yalniz enkoder okuyan Roboteq surucusunu kurar (roboteq.launch.py ile ayni geometri).

    EKF aciksa odom -> base_link'i EKF yayinlar, surucu yayinlamaz (iki yayinci cakisir).

    Returns:
        Surucu dugumu.
    """
    robot_file = os.path.join(get_package_share_directory('description'), 'config', 'robot.yaml')
    with open(robot_file) as handle:
        geometry = yaml.safe_load(handle)['geometry']
    overrides = {
        'wheel_radius': float(geometry['wheel_radius']),
        'track_width': float(geometry['track_width']),
        'publish_tf': ParameterValue(
            PythonExpression(["'", LaunchConfiguration('ekf'), "' != 'true'"]), value_type=bool),
    }
    params = os.path.join(get_package_share_directory('bringup'), 'config', 'roboteq.yaml')
    return Node(
        package='roboteq_driver', executable='roboteq_node', name='roboteq_driver',
        output='screen', parameters=[params, overrides], condition=_flag('encoders'))


def generate_launch_description() -> LaunchDescription:
    """Sensorleri, robot modelini ve RViz'i kurar.

    Returns:
        Launch tanimi.
    """
    share = get_package_share_directory('bringup')
    default_realsense = os.path.join(
        get_package_share_directory('realsense_bringup'), 'config', 'realsense.yaml')

    def flag_argument(name: str, default: str, description: str) -> DeclareLaunchArgument:
        """Metin degerli bir launch argumani tanimlar."""
        return DeclareLaunchArgument(name, default_value=default, description=description)

    return LaunchDescription([
        flag_argument('lidar', 'true', 'Hokuyo lidar acilsin mi'),
        flag_argument('camera', 'true', 'RealSense D455 acilsin mi'),
        flag_argument('encoders', 'true', 'Roboteq surucusu (enkoder, /wheel_odom) acilsin mi'),
        flag_argument('ekf', 'false', 'EKF (enkoder + D455 gyro) acilsin mi'),
        flag_argument('rviz', 'true', 'RViz acilsin mi'),
        DeclareLaunchArgument(
            'realsense_config', default_value=default_realsense,
            description='realsense2_camera ayar dosyasi (sunum icin tam profil)'),
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(share, 'rviz', 'sunum.rviz'),
            description='RViz ayar dosyasi'),
        DeclareLaunchArgument(
            'fixed_frame',
            default_value=PythonExpression([
                "'odom' if '", LaunchConfiguration('encoders'), "' == 'true' or '",
                LaunchConfiguration('ekf'), "' == 'true' else 'base_link'"]),
            description='RViz sabit cercevesi; surucu ve EKF yoksa odom olmadigi icin base_link'),
        _include('description', 'description.launch.py', {'rviz': 'false'}),
        _include('hokuyo_bringup', 'hokuyo.launch.py', condition=_flag('lidar')),
        _include('realsense_bringup', 'realsense.launch.py',
                 {'config_file': LaunchConfiguration('realsense_config')},
                 condition=_flag('camera')),
        _roboteq_node(),
        _include('localization', 'localization.launch.py', {'slam': 'false'},
                 condition=_flag('ekf')),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config'),
                       '-f', LaunchConfiguration('fixed_frame')],
            condition=_flag('rviz')),
    ])
