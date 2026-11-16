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

"""GECICI demo launch'i kuru calistirilir: hicbir surec baslamaz, donanima dokunulmaz."""

import os
from pathlib import Path
from typing import Iterator, List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, IncludeLaunchDescription, TimerAction
from launch.actions.execute_local import ExecuteLocal
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
import pytest
import yaml

DRY_RUN_S = 6.0
"""Launch'in acilmasi icin sure [s]; lifecycle komutu servis bekledigi icin kendi bitmez."""


@pytest.fixture(scope='module')
def started() -> Iterator[List[List[str]]]:
    """Launch'i surec baslatmadan yurutur, baslatilacak komutlari toplar."""
    commands: List[List[str]] = []

    def record_only(self: ExecuteLocal, context: object) -> None:
        """Sureci baslatmak yerine son komutu kaydeder."""
        self.prepare(context)
        commands.append(list(self.process_description.final_cmd))

    with pytest.MonkeyPatch.context() as patch:
        patch.setenv('ROS_DOMAIN_ID', '93')
        patch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
        patch.setattr(ExecuteLocal, 'execute', record_only)
        path = os.path.join(
            get_package_share_directory('slam_demo'), 'launch', 'ekf_mapping.launch.py')
        service = LaunchService()
        service.include_launch_description(LaunchDescription([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(path),
                launch_arguments={'map_update_interval': '5.0'}.items()),
            TimerAction(period=DRY_RUN_S, actions=[EmitEvent(event=Shutdown())]),
        ]))
        service.run()
        yield commands


def _parameters(commands: List[List[str]], executable: str) -> dict:
    """Komutun parametre dosyalarini birlestirir."""
    command = next(item for item in commands if executable in ' '.join(item))
    merged: dict = {}
    for index, part in enumerate(command):
        if part == '--params-file':
            content = yaml.safe_load(Path(command[index + 1]).read_text())
            for section in content.values():
                merged.update(section['ros__parameters'])
    return merged


def test_runs_ekf_camera_slam_gamepad_and_bridge(started: List[List[str]]) -> None:
    """EKF, kamera, lidar, slam, kol ve kopru acilir."""
    joined = ' '.join(' '.join(command) for command in started)
    for executable in ('ekf_node', 'imu_preprocess', 'realsense2_camera',
                       'async_slam_toolbox_node', 'urg_node_driver', 'gamepad_udp_sender',
                       'mapping_pause'):
        assert executable in joined, executable


def test_driver_leaves_odom_tf_to_ekf_and_limits_speed(started: List[List[str]]) -> None:
    """Surucu odom TF'i yayinlamaz (EKF yayinlar) ve 0.30 m/s ile sinirlidir."""
    parameters = _parameters(started, 'roboteq_node')
    assert parameters['publish_tf'] is False
    assert parameters['max_linear_vel'] == pytest.approx(0.30)


def test_map_update_interval_reaches_slam(started: List[List[str]]) -> None:
    """map_update_interval argumani slam_toolbox ayarina gecer, diger ayarlar korunur."""
    parameters = _parameters(started, 'async_slam_toolbox_node')
    assert parameters['map_update_interval'] == pytest.approx(5.0)
    assert parameters['mode'] == 'mapping'
