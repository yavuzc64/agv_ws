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

Tablet koprusu (mobile_server, port 8095) her zaman birlikte acilir, ama yigin acildiktan sonra:
agv_manager'in modu BOOT'tan cikinca (tum gruplar acildi) baslar; manager hic hazir olmazsa
MOBILE_SERVER_WAIT_S sonra yine baslar. Yalniz istemci olarak agv_manager'a baglanir, robotu
kendi surmez. Kapatmak: mobile_server:=false.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, LogInfo,
    RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Manager hazir olmazsa koprunun en gec acilma suresi [s].
MOBILE_SERVER_WAIT_S = 300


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
        DeclareLaunchArgument('mobile_server', default_value='true',
                              description='true: tablet koprusu da acilir'),
        _mobile_server(),
        Node(package='agv_manager', executable='agv_manager', name='agv_manager',
             output='screen', parameters=[LaunchConfiguration('params_file')],
             # Manager gruplarini kapatmak icin 17 s'ye kadar surebilir; launch varsayilani (5 s)
             # onu yarida oldurup surecleri sahipsiz birakir.
             sigterm_timeout='25', sigkill_timeout='5'),
    ])


def _mobile_server():
    """Tablet koprusunu manager hazir olunca baslatir; paket kurulu degilse yigini engellemez.

    agv_manager acilista BOOT modundadir ve gruplar acilinca cikar; kopru o ana kadar beklenir.
    Bekleme zaman asimina ugrarsa da kopru yine acilir.

    Returns:
        Launch eylemi.
    """
    try:
        share = get_package_share_directory('mobile_server')
    except PackageNotFoundError:
        return LogInfo(msg='mobile_server paketi kurulu degil: tablet koprusu acilmadi')
    bridge = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(share, 'launch', 'mobile_server.launch.py')))
    # --field mode ile suzgecteki m modun kendisidir (tam sayi), mesaj degil.
    # echo bitince de 1 dondurur; launch gunlugunde "process has died" yazmasin diye true ile biter.
    wait = ExecuteProcess(
        cmd=['sh', '-c',
             f'timeout {MOBILE_SERVER_WAIT_S} ros2 topic echo --once --filter "m != 0" '
             '--field mode /agv_manager/state agv_nav_msgs/msg/ManagerState; true'],
        output='log', name='mobile_server_bekle')
    return GroupAction([
        LogInfo(msg='tablet koprusu agv_manager hazir olunca (BOOT bitince) acilacak'),
        wait,
        RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=[
            LogInfo(msg='tablet koprusu aciliyor'), bridge])),
    ], condition=IfCondition(LaunchConfiguration('mobile_server')))
