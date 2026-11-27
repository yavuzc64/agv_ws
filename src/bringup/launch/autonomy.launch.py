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

"""Otonom yigin: tek komutla agv_manager'i acar; gerisini manager kendisi baslatir ve denetler.

MOTOR SURER. Her surus ayri onayla: hiz tavani 0.40 m/s (manager.yaml drive grubu ve
local_planner.yaml v_max), e-stop elde, rota bos. Kol her zaman onceliklidir ve carpisma
monitorunu atlar.

    export ROS_DOMAIN_ID=42
    ros2 launch bringup autonomy.launch.py
    ros2 launch bringup autonomy.launch.py params_file:=<yol>/manager.yaml

Manager'in actigi gruplar (agv_manager/config/manager.yaml): drive (surucu, kol, twist_mux,
PLC), lidar, camera_imu, description, localization (EKF), navigation (Nav2 + ozel dugumler).
Laptopta: ros2 launch bringup remote_viewer.launch.py view:=customnav. Baslangic pozu RViz
"2D Pose Estimate", hedef "2D Goal Pose" ile verilir. Durum:
ros2 topic echo /agv_manager/state. Yardim cagrisini kapatma:
ros2 service call /agv_manager/acknowledge std_srvs/srv/Trigger
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """agv_manager dugumunu parametre dosyasiyla kurar.

    Returns:
        Launch tanimi.
    """
    default_params = os.path.join(
        get_package_share_directory('agv_manager'), 'config', 'manager.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='agv_manager parametre dosyasi'),
        Node(package='agv_manager', executable='agv_manager', name='agv_manager',
             output='screen', parameters=[LaunchConfiguration('params_file')],
             # Manager gruplarini kapatmak icin 17 s'ye kadar surebilir; launch varsayilani (5 s)
             # onu yarida oldurup surecleri sahipsiz birakir.
             sigterm_timeout='25', sigkill_timeout='5'),
    ])
