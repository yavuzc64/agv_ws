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

"""Tablet koprusu Node sunucusunu baslatir; agv_manager acik olmasa da acilir.

Ornek: ros2 launch mobile_server mobile_server.launch.py port:=8095 media:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import EnvironmentVariable, LaunchConfiguration

# Aracin konusma sesi: 'erkek' ya da 'kadin'. Kalici secim burada yapilir.
VOICE = 'kadin'


def generate_launch_description() -> LaunchDescription:
    """Node sureci baslatir; ayarlar config/mobile_server.yaml'dan, port launch'tan gelir."""
    share = get_package_share_directory('mobile_server')
    arguments = [
        DeclareLaunchArgument('port', default_value='8095', description='HTTP portu'),
        DeclareLaunchArgument('mock', default_value='0',
                              description='1 ise ROS yerine sahte istemci (gelistirme)'),
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'mobile_server.yaml'),
                              description='Ayar dosyasi'),
        DeclareLaunchArgument(
            'media', default_value=EnvironmentVariable('MOBILE_SERVER_MEDIA', default_value=''),
            description='true/false: tablet medya katmani; bos ise ayar dosyasi gecerli'),
        DeclareLaunchArgument(
            'voice', default_value=VOICE, choices=['erkek', 'kadin'],
            description='Konusma sesi; kalici degisiklik icin dosya basindaki VOICE'),
    ]
    server = ExecuteProcess(
        cmd=['node', os.path.join(share, 'src', 'index.js')],
        cwd=share,
        output='screen',
        additional_env={
            'MOBILE_SERVER_PORT': LaunchConfiguration('port'),
            'MOBILE_SERVER_MOCK': LaunchConfiguration('mock'),
            'MOBILE_SERVER_CONFIG': LaunchConfiguration('config'),
            'MOBILE_SERVER_MEDIA': LaunchConfiguration('media'),
            'MOBILE_SERVER_VOICE': LaunchConfiguration('voice'),
        },
    )
    return LaunchDescription(arguments + [server])
