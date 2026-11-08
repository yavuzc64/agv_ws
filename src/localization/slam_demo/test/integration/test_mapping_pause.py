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

"""Duraklatma koprusu gercek slam_toolbox ve sahte dunyayla: idempotent, harita gercekten durur.

Donanim yok; domain 93 ve LOCALHOST sayesinde gercek robota karismaz. Yaklasik 60 sn surer.
"""

import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Dict, Iterator, List, Optional

from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool

RUN_S = 70.0
"""Sahte surusun suresi [s]; testin tamamini kapsar."""
STOP_TIMEOUT_S = 25.0
"""slam_toolbox SIGINT ile yavas kapanir [s]."""
PAUSED_GROWTH_LIMIT = 50
"""Duraklatmadan hemen once kuyruga girmis tek tarama birkac hucre ekleyebilir [hucre]."""


def _start(command: List[str], env: Dict[str, str], log: Path) -> subprocess.Popen:
    """Komutu kendi surec grubunda baslatir."""
    return subprocess.Popen(
        command, env=env, stdout=log.open('w'), stderr=subprocess.STDOUT, start_new_session=True)


def _stop(process: subprocess.Popen) -> None:
    """Surec grubuna SIGINT gonderip bekler."""
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=STOP_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


class Probe(Node):
    """Kopru durumunu ve haritayi izler, servisi cagirir."""

    def __init__(self) -> None:
        """Abonelikleri ve istemciyi kurar."""
        super().__init__('mapping_pause_probe')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state: Optional[str] = None
        self.bridge_alone_state = False
        self.known_cells = 0
        self.create_subscription(String, '/mapping/state', self._on_state, qos)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos)
        self.client = self.create_client(SetBool, '/mapping/set_paused')

    def _on_state(self, message: String) -> None:
        """Son durumu saklar."""
        self.state = message.data

    def _on_map(self, message: OccupancyGrid) -> None:
        """Bilinen hucre sayisini saklar."""
        self.known_cells = sum(1 for value in message.data if value != -1)

    def spin_for(self, duration_s: float) -> None:
        """Dugumu verilen sure dondurur."""
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_state(self, expected: str, timeout_s: float) -> bool:
        """Durum beklenen degere gelene kadar bekler."""
        end = time.monotonic() + timeout_s
        while self.state != expected and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.state == expected

    def set_paused(self, paused: bool) -> SetBool.Response:
        """Servisi cagirip cevabi bekler."""
        assert self.client.wait_for_service(timeout_sec=10.0)
        future = self.client.call_async(SetBool.Request(data=paused))
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        assert future.done()
        return future.result()


@pytest.fixture()
def probe(tmp_path: Path) -> Iterator[Probe]:
    """Kopruyu, slam_toolbox'i ve sahte dunyayi baslatir."""
    env = dict(os.environ)
    env.update(ROS_DOMAIN_ID='93', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    fake_world = Path(__file__).resolve().parents[1] / 'fake_world.py'
    processes = [_start(['ros2', 'run', 'slam_demo', 'mapping_pause'], env,
                        tmp_path / 'bridge.log')]
    with pytest.MonkeyPatch.context() as patch:
        patch.setenv('ROS_DOMAIN_ID', '93')
        patch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
        rclpy.init()
    node = Probe()
    try:
        node.bridge_alone_state = node.wait_state('unknown', 10.0)
        processes.append(_start(
            ['ros2', 'launch', 'localization', 'localization.launch.py', 'ekf:=false'],
            env, tmp_path / 'slam.log'))
        time.sleep(3.0)
        processes.append(_start([sys.executable, str(fake_world), '--duration', str(RUN_S)],
                                env, tmp_path / 'world.log'))
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        for process in reversed(processes):
            _stop(process)


def test_pause_is_idempotent_and_stops_mapping(probe: Probe) -> None:
    """Duraklatma haritayi durdurur, tekrar istek bir sey degistirmez, devam haritayi buyutur."""
    assert probe.bridge_alone_state, 'slam_toolbox yokken durum unknown olmali'
    assert probe.wait_state('mapping', 20.0)
    probe.spin_for(8.0)
    first = probe.set_paused(True)
    assert first.success and first.message == 'paused', first.message
    assert probe.wait_state('paused', 3.0)
    probe.spin_for(2.5)
    paused_cells = probe.known_cells
    probe.spin_for(10.0)
    assert probe.known_cells - paused_cells < PAUSED_GROWTH_LIMIT
    again = probe.set_paused(True)
    assert again.success and again.message == 'zaten paused', again.message
    assert probe.state == 'paused'
    resumed = probe.set_paused(False)
    assert resumed.success and resumed.message == 'mapping', resumed.message
    assert probe.wait_state('mapping', 3.0)
    probe.spin_for(10.0)
    assert probe.known_cells - paused_cells > 5 * PAUSED_GROWTH_LIMIT
