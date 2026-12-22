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

"""Konum kestirimi: EKF ile odom -> base_link, slam_toolbox ile map -> odom.

EKF girisleri: tekerlek odometrisi ve D455 jiroskobu (odom_fusion/imu_preprocess ile duzeltilmis).
Lidar yalnizca slam_toolbox'a girer.

Kullanim:
    ros2 launch localization localization.launch.py
    ros2 launch localization localization.launch.py slam:=false
    ros2 launch localization localization.launch.py ekf:=false
    ros2 launch localization localization.launch.py slam:=false use_sim_time:=true  # bag icin
    ros2 launch localization localization.launch.py slam:=false adaptive:=true  # patinaj kapisi
    ros2 launch localization localization.launch.py slam:=false lidar_vx:=true  # lidar duzeltmesi

Onkosul: sensorler (hokuyo, realsense) ve robot modeli (description) ayrica calismali. EKF acikken
surucu odom -> base_link'i yayinlamamali (bringup manual_drive odom_tf:=false); ekf:=false ise
surucu yayinlamalidir (odom_tf:=true).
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


def generate_launch_description() -> LaunchDescription:
    """imu_preprocess, EKF ve slam_toolbox dugumlerini kurar.

    slam_toolbox bir lifecycle dugumudur; duz Node ile acilirsa unconfigured kalir ve harita
    uretmez. Bu yuzden configure ve activate gecislerini yapan upstream launch dahil edilir.

    Returns:
        Launch tanimi.
    """
    config = os.path.join(get_package_share_directory('localization'), 'config')
    slam_launch = os.path.join(
        get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time = {'use_sim_time': use_sim_time}
    ekf = LaunchConfiguration('ekf')
    adaptive = LaunchConfiguration('adaptive')
    lidar_vx = LaunchConfiguration('lidar_vx')
    use_gate = PythonExpression(
        ["'", adaptive, "' == 'true' or '", lidar_vx, "' == 'true'"])
    wheel_topic = {'odom0': PythonExpression(
        ["'/wheel_odom/adaptive' if ", use_gate, " else '/wheel_odom'"])}
    gate_mode = {
        'yaw_gate_enabled': ParameterValue(adaptive, value_type=bool),
        'health_topic': ParameterValue(PythonExpression(
            ["'/motion_health' if '", lidar_vx, "' == 'true' else ''"]), value_type=str)}
    return LaunchDescription([
        DeclareLaunchArgument(
            'slam', default_value='true', description='slam_toolbox map -> odom yayinlasin mi'),
        DeclareLaunchArgument(
            'ekf', default_value='true', description='EKF odom -> base_link yayinlasin mi'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Saat /clock mu; yalnizca bag tekrarinda true'),
        DeclareLaunchArgument(
            'adaptive', default_value='false',
            description='Patinaj kapisi (slip_gate) acik mi; EKF /wheel_odom/adaptive okur'),
        DeclareLaunchArgument(
            'lidar_vx', default_value='false',
            description='Ileri hiz lidarla olculen patinaja gore duzeltilsin mi (motion_health '
                        'v_ref_probe > 0 iken); EKF /wheel_odom/adaptive okur'),
        DeclareLaunchArgument(
            'slam_params_file', default_value=os.path.join(config, 'slam_toolbox.yaml'),
            description='slam_toolbox parametre dosyasi'),
        DeclareLaunchArgument(
            'save_interval', default_value='60.0',
            description='slam:=true iken harita aralikli kayit periyodu [s]'),
        DeclareLaunchArgument(
            'resume', default_value='',
            description='Bos: yeni harita. latest veya uzantisiz pose graph yolu: o kayittan '
                        'devam (RViz 2D Pose Estimate bekler)'),
        DeclareLaunchArgument(
            'ekf_params_file', default_value=os.path.join(config, 'ekf.yaml'),
            description='EKF parametre dosyasi'),
        Node(
            package='odom_fusion',
            executable='slip_gate',
            name='slip_gate',
            output='screen',
            parameters=[os.path.join(config, 'slip_gate.yaml'), sim_time, gate_mode],
            condition=IfCondition(use_gate),
        ),
        Node(
            package='odom_fusion',
            executable='imu_preprocess',
            name='imu_preprocess',
            output='screen',
            parameters=[os.path.join(config, 'imu_preprocess.yaml'), sim_time],
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[LaunchConfiguration('ekf_params_file'), sim_time, wheel_topic],
            condition=IfCondition(ekf),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'slam_params_file': LaunchConfiguration('slam_params_file'),
                'use_sim_time': use_sim_time,
                'autostart': 'true',
                'use_lifecycle_manager': 'false',
            }.items(),
            condition=IfCondition(LaunchConfiguration('slam')),
        ),
        Node(
            package='mapping',
            executable='mapping_pause',
            name='mapping_pause',
            output='screen',
            parameters=[sim_time],
            condition=IfCondition(LaunchConfiguration('slam')),
        ),
        Node(
            package='mapping',
            executable='map_autosave',
            name='map_autosave',
            output='screen',
            parameters=[{'save_interval': ParameterValue(
                LaunchConfiguration('save_interval'), value_type=float)}],
            condition=IfCondition(LaunchConfiguration('slam')),
        ),
        Node(
            package='mapping',
            executable='map_resume',
            name='map_resume',
            output='screen',
            parameters=[{'posegraph': LaunchConfiguration('resume')}],
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration('slam'), "' == 'true' and '",
                 LaunchConfiguration('resume'), "' != ''"])),
        ),
    ])
