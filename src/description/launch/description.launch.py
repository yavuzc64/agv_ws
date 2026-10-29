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

"""Robot tanimini yayinlar: xacro -> robot_state_publisher, istege bagli RViz.

Kullanim:
    ros2 launch description description.launch.py
    ros2 launch description description.launch.py rviz:=true fixed_frame:=base_link

fixed_frame: RViz sabit cercevesi. Surucu/EKF yokken odom cercevesi olmadigi icin
base_link verilir.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Robot_state_publisher ve RViz dugumlerini kurar.

    Tekerlek eklemlerinin acisi roboteq_driver'in joint_states yayinindan gelir; surucu
    calismiyorsa tekerlek TF'leri eksik kalir, diger statik cerceveler yine yayinlanir.

    Returns:
        Launch tanimi.
    """
    share = get_package_share_directory('description')
    robot_description = ParameterValue(
        Command([
            'xacro ', os.path.join(share, 'urdf', 'agv.urdf.xacro'),
            ' robot_file:=', LaunchConfiguration('robot_file'),
        ]),
        value_type=str,
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_file', default_value=os.path.join(share, 'config', 'robot.yaml'),
            description='Geometri ve sensor montaj dosyasi'),
        DeclareLaunchArgument('rviz', default_value='false', description='RViz acilsin mi'),
        DeclareLaunchArgument(
            'fixed_frame', default_value='odom', description='RViz sabit cercevesi'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=[
                '-d', os.path.join(share, 'rviz', 'agv.rviz'),
                '-f', LaunchConfiguration('fixed_frame'),
            ],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])
