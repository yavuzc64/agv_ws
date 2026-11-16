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

"""Saha launch'i kuru calistirilir: hicbir surec baslamaz, donanima dokunulmaz."""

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
def started(tmp_path_factory: pytest.TempPathFactory) -> Iterator[List[List[str]]]:
    """Launch'i surec baslatmadan yurutur, baslatilacak komutlari toplar."""
    commands: List[List[str]] = []

    def record_only(self: ExecuteLocal, context: object) -> None:
        """Sureci baslatmak yerine son komutu kaydeder."""
        self.prepare(context)
        commands.append(list(self.process_description.final_cmd))

    with pytest.MonkeyPatch.context() as patch:
        patch.setenv('ROS_DOMAIN_ID', '93')
        patch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
        patch.setenv('SLAM_DEMO_LOG_ROOT', str(tmp_path_factory.mktemp('sessions')))
        patch.setattr(ExecuteLocal, 'execute', record_only)
        path = os.path.join(
            get_package_share_directory('slam_demo'), 'launch', 'mapping_session.launch.py')
        service = LaunchService()
        service.include_launch_description(LaunchDescription([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(path), launch_arguments={'session': 'S0'}.items()),
            TimerAction(period=DRY_RUN_S, actions=[EmitEvent(event=Shutdown())]),
        ]))
        service.run()
        yield commands


def _driver_parameters(commands: List[List[str]]) -> dict:
    """Surucu komutunun parametre dosyalarini birlestirir."""
    command = next(item for item in commands if 'roboteq_node' in item[0])
    merged: dict = {}
    for index, part in enumerate(command):
        if part == '--params-file':
            content = yaml.safe_load(Path(command[index + 1]).read_text())
            for section in content.values():
                merged.update(section['ros__parameters'])
    return merged


def test_session_uses_lidar_and_wheel_odom_only(started: List[List[str]]) -> None:
    """EKF ve kamera yok; slam, lidar ve surucu var."""
    joined = ' '.join(' '.join(command) for command in started)
    assert 'ekf_node' not in joined
    assert 'realsense2_camera' not in joined
    assert 'async_slam_toolbox_node' in joined
    assert 'urg_node_driver' in joined


def test_session_limits_speed_and_keeps_driver_tf(started: List[List[str]]) -> None:
    """Surucu 0.30 m/s ile sinirli ve odom -> base_link'i kendisi yayinlar."""
    parameters = _driver_parameters(started)
    assert parameters['max_linear_vel'] == pytest.approx(0.30)
    assert parameters['max_angular_vel'] == pytest.approx(2 * 0.30 / 0.535)
    assert parameters['publish_tf'] is True


def test_session_records_bag_and_resources(started: List[List[str]]) -> None:
    """Bag kaydi ve kaynak olcumu oturum klasorune yazar."""
    bag = next(item for item in started if 'record' in item)
    assert 'mcap' in bag
    assert '/scan' in bag and '/wheel_odom' in bag and '/tf' in bag
    assert any('monitor' in item for item in started)
