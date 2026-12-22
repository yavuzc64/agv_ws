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

"""Uctan uca zincir: sahte dunya, gercek slam_toolbox, kayit, harita kaydi ve karne.

Donanim yok; domain 93 ve LOCALHOST sayesinde gercek robota karismaz. Yaklasik 90 sn surer.
"""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Dict, List

RUN_S = 45.0
"""Sahte surusun suresi [s]; bir turu tamamlar."""
STOP_TIMEOUT_S = 25.0
"""slam_toolbox SIGINT ile yavas kapanir; launch 15 sn icinde zorlar [s]."""


def _environment(root: Path) -> Dict[str, str]:
    """Gercek robottan yalitilmis ortam hazirlar."""
    env = dict(os.environ)
    env.update(ROS_DOMAIN_ID='93', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               SLAM_DEMO_LOG_ROOT=str(root))
    return env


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


def test_pipeline_produces_map_and_scorecard(tmp_path: Path) -> None:
    """Sahte surusten harita cikar ve yuzde 2 odometri olcek hatasi karnede gorunur."""
    session = tmp_path / 'session'
    session.mkdir()
    env = _environment(tmp_path)
    fake_world = Path(__file__).resolve().parents[1] / 'fake_world.py'
    slam = _start(['ros2', 'launch', 'localization', 'localization.launch.py', 'ekf:=false'],
                  env, tmp_path / 'slam.log')
    time.sleep(3.0)
    bag = _start(['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(session / 'bag'), '--topics',
                  '/scan', '/wheel_odom', '/tf', '/tf_static', '/rosout'],
                 env, tmp_path / 'bag.log')
    monitor = _start(['ros2', 'run', 'slam_demo', 'slam_demo', 'monitor',
                      '--out', str(session / 'resources.csv')], env, tmp_path / 'monitor.log')
    time.sleep(2.0)
    world = _start([sys.executable, str(fake_world), '--duration', str(RUN_S)],
                   env, tmp_path / 'world.log')
    try:
        time.sleep(RUN_S - 8.0)
        saved = subprocess.run(
            ['ros2', 'run', 'slam_demo', 'slam_demo', 'save', str(session)],
            env=env, capture_output=True, text=True, timeout=120)
        world.wait(timeout=RUN_S)
    finally:
        for process in (bag, monitor, world, slam):
            _stop(process)
    assert saved.returncode == 0, saved.stdout + saved.stderr
    for name in ('map.pgm', 'map.yaml', 'posegraph.posegraph', 'posegraph.data'):
        assert (session / name).exists(), name
    analyzed = subprocess.run(
        ['ros2', 'run', 'slam_demo', 'slam_demo', 'analyze', str(session)],
        env=env, capture_output=True, text=True, timeout=120)
    assert analyzed.returncode == 0, analyzed.stdout + analyzed.stderr
    result = json.loads((session / 'metrics.json').read_text())
    values = result['metrics']
    assert 0.5 < values['path_ratio_error_pct'] < 3.5, values
    assert values['scan_gaps_count'] == 0, values
    assert values['tf_rate_error_pct'] < 10.0, values
    assert result['info']['beam_counts'] == [1081]
    assert (session / 'karne.md').exists()
    assert (session / 'plots' / 'trajectory.png').exists()
