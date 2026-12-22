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

"""Surec gruplarinin sahipsiz surec birakmadan kapandigini gercek sureclerle dener."""

import os
import signal
import subprocess
import sys
import time

from agv_manager.nodes.process_guard import is_group_alive
from agv_manager.nodes.process_runner import SubprocessRunner

# Ana surec hemen cikar; cocuk SIGINT ve SIGTERM'i yok sayip asili kalir.
STUBBORN_CHILD = ('import signal, time; signal.signal(signal.SIGINT, signal.SIG_IGN); '
                  'signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(60)')
LEADER = ('import subprocess, sys, time; '
          f'subprocess.Popen([sys.executable, "-c", {STUBBORN_CHILD!r}]); time.sleep(0.3)')


def wait_until(condition, timeout_s: float) -> bool:
    """Kosul saglanana ya da sure dolana kadar bekler."""
    deadline_s = time.monotonic() + timeout_s
    while time.monotonic() < deadline_s:
        if condition():
            return True
        time.sleep(0.05)
    return condition()


def test_child_left_behind_by_the_leader_is_killed() -> None:
    """Ana surec bitip cocuk asili kalirsa grup zorla kapatilir ve bildirilir."""
    reports = []
    runner = SubprocessRunner(reports.append)
    runner.start('group', [sys.executable, '-c', LEADER])
    group_id = runner._processes['group'].pid
    time.sleep(1.0)
    assert is_group_alive(group_id)
    assert wait_until(lambda: not runner.is_alive('group'), 5.0)
    assert not is_group_alive(group_id)
    assert reports


def test_guard_stops_groups_when_the_manager_is_killed() -> None:
    """Manager SIGKILL ile olse de bekci actigi grubu kapatir."""
    script = ('import sys, time\n'
              'from agv_manager.nodes.process_runner import SubprocessRunner\n'
              'runner = SubprocessRunner()\n'
              'runner.start("g", [sys.executable, "-c", "import time; time.sleep(60)"])\n'
              'print(runner._processes["g"].pid, flush=True)\n'
              'time.sleep(60)\n')
    environment = dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path))
    manager = subprocess.Popen([sys.executable, '-c', script], stdout=subprocess.PIPE,
                               text=True, env=environment)
    group_id = int(manager.stdout.readline())
    assert is_group_alive(group_id)
    manager.send_signal(signal.SIGKILL)
    manager.wait()
    assert wait_until(lambda: not is_group_alive(group_id), 12.0)
