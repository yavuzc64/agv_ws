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

"""RealSense kamerayi uzaktan izlemeye uygun dusuk bant genisligi ayariyla baslatir.

realsense.launch.py'yi config/realsense_remote.yaml ile cagirir: 424x240 @5 Hz, nokta bulutu ve
hizalanmis derinlik kapali, IMU acik. full_stack ile birlikte kullanilacaksa full_stack'e
realsense:=false verilir; ayni kamerayi iki surec acamaz. Kullanim:
    ros2 launch realsense_bringup realsense_remote.launch.py
    ros2 launch realsense_bringup realsense_remote.launch.py config_file:=/yol/ozel.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    """Realsense.launch.py'yi dusuk bant genisligi yaml dosyasiyla cagirir.

    Returns:
        Launch tanimi.
    """
    package_share = get_package_share_directory('realsense_bringup')
    remote_config = os.path.join(package_share, 'config', 'realsense_remote.yaml')
    base_launch = os.path.join(package_share, 'launch', 'realsense.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=remote_config,
            description='realsense2_camera ayar dosyasi (varsayilan: dusuk bant genisligi)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch),
            launch_arguments={'config_file': LaunchConfiguration('config_file')}.items(),
        ),
    ])
