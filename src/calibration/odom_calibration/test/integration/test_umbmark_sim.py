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

"""T5 kareleri sahte robotla gercekten surulur; UMBmark gercek geometriyi geri bulur."""

import math
import os
from pathlib import Path
import re
import threading
from typing import Iterator

from odom_calibration import cli
from odom_calibration.calib_math import wrap_angle
from odom_calibration.fake_robot import FakeRobot
from odom_calibration.runner import RunnerNode
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor

TRUE_LEFT, TRUE_RIGHT, TRUE_TRACK = 0.099, 0.101, 0.55
"""Sahte robotun gercek geometrisi; ortalama yaricap nominal 0.10 oldugu icin olcek 1'dir."""


class Rig:
    """Sahte robot ve kosucu dugumu icin duz bir tutucu."""


@pytest.fixture()
def rig() -> Iterator[Rig]:
    """Nominalden farkli (simetrik yaricap, buyuk iz) geometrili sahte robotu kurar."""
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_DOMAIN_ID'] = '92'
    rclpy.init(args=['--ros-args', '-p', f'true_radius_left:={TRUE_LEFT}',
                     '-p', f'true_radius_right:={TRUE_RIGHT}', '-p', f'true_track:={TRUE_TRACK}'])
    r = Rig()
    r.robot = FakeRobot()
    r.node = RunnerNode()
    ex = SingleThreadedExecutor()
    ex.add_node(r.robot)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    yield r
    r.node.destroy_node()
    ex.shutdown()
    r.robot.destroy_node()
    rclpy.shutdown()
    th.join(timeout=2)


def suggested(text: str, key: str) -> float:
    """Rapordaki 'anahtar : eski -> yeni' satirindan yeni degeri okur."""
    match = re.search(rf'{key}\s*:\s*[\d.]+ -> ([\d.]+)', text)
    assert match, f'{key} satiri yok:\n{text}'
    return float(match.group(1))


PENS_WORLD = ((3.0, 0.4), (-0.7, 1.2))
"""Yere sabitlenen iki kalemin dunya konumu [m]; 1.5 m'lik iki karenin de disinda."""

LIDAR_X = 0.25
"""Testte kullanilan lidar kolu [m] (--lidar-pose ile verilir, robot.yaml'a bagli kalmaz)."""


def pen_reading(robot: FakeRobot, index: int) -> tuple:
    """Robotun gercek pozunda lidarin kalemi hangi mesafe [cm] ve acida gordugunu verir."""
    th = robot.true_yaw
    lx = robot.true_x + LIDAR_X * math.cos(th)
    ly = robot.true_y + LIDAR_X * math.sin(th)
    px, py = PENS_WORLD[index]
    bearing = math.degrees(wrap_angle(math.atan2(py - ly, px - lx) - th))
    return math.hypot(px - lx, py - ly) * 100.0, bearing


def test_cw_and_ccw_squares_recover_the_true_geometry(rig: Rig, tmp_path: Path) -> None:
    """Kosucu CW ve CCW kareyi surer; kalem okumalari girilince iz ve yaricaplar bulunur."""

    def answer(prompt: str) -> str:
        """Kalem sorularina robotun o anki gercek pozundan okuma verir, gerisini gecer."""
        for index, name in enumerate(('K1', 'K2')):
            if f'{name} mesafe' in prompt:
                return f'{pen_reading(rig.robot, index)[0]:.4f}'
            if f'{name} aci' in prompt:
                return f'{pen_reading(rig.robot, index)[1]:.5f}'
        return ''

    args = cli.build_parser().parse_args(
        ['t5', '--side', '1.5', '--speed', '0.4', '--rate', '0.5', '--repeat', '1',
         '--dir', 'both', '--log-dir', str(tmp_path), '--session', 'e2e',
         '--lidar-pose', f'{LIDAR_X},0,0'])
    code = cli.run_session(cli.make_specs(args), args, rig.node, input_fn=answer,
                           say=lambda _m: None)
    assert code == 0
    lines = []
    args2 = cli.build_parser().parse_args(
        ['umbmark', '--log-dir', str(tmp_path), '--session', 'e2e'])
    assert cli.cmd_umbmark(args2, say=lines.append) == 0
    text = '\n'.join(lines)
    assert not lines[0].startswith('DIKKAT')
    # Program kenar sonunda birkac cm erken frenler; tam degil yakin deger beklenir.
    assert suggested(text, 'track_width') == pytest.approx(TRUE_TRACK, abs=0.01), text
    assert suggested(text, 'r_sol') == pytest.approx(TRUE_LEFT, abs=0.001), text
    assert suggested(text, 'r_sag') == pytest.approx(TRUE_RIGHT, abs=0.001), text
