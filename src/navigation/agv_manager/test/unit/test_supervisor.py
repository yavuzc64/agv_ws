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

"""Surec denetleyicisini sahte saat ve sahte calistiriciyla denetler (ROS gerekmez)."""

from typing import Dict, List

from agv_manager.core.supervisor import GroupConfig, GroupHealth, GroupState, Supervisor

HEALTHY = GroupHealth()
SICK = GroupHealth(['konu bayat: /scan'])


class FakeRunner:
    """Surecleri bellekte tutan calistirici; stop istegi sureci hemen oldurur."""

    def __init__(self) -> None:
        """Bos tabloyla kurar."""
        self.alive: Dict[str, bool] = {}
        self.starts: List[str] = []
        self.stops: List[str] = []
        self.stop_is_instant = True

    def start(self, name: str, command: List[str]) -> None:
        """Sureci calisiyor olarak isaretler."""
        self.alive[name] = True
        self.starts.append(name)

    def request_stop(self, name: str) -> None:
        """Durdurma istegini kaydeder."""
        self.stops.append(name)
        if self.stop_is_instant:
            self.alive[name] = False

    def is_alive(self, name: str) -> bool:
        """Surec calisiyor mu."""
        return self.alive.get(name, False)


def _supervisor(**overrides) -> tuple:
    """Tek gruplu (lidar) bir denetleyici ve calistiricisini dondurur."""
    runner = FakeRunner()
    config = GroupConfig(name='lidar', command=['x'], startup_grace_s=10.0,
                         unhealthy_grace_s=2.0, max_restarts=2, restart_backoff_s=3.0,
                         **overrides)
    supervisor = Supervisor([config], runner)
    supervisor.start_all(0.0)
    return supervisor, runner


def test_group_becomes_running_when_healthy() -> None:
    """Acilan grup saglikli olunca RUNNING olur."""
    supervisor, _ = _supervisor()
    assert supervisor.state('lidar') is GroupState.STARTING
    supervisor.tick(1.0, {'lidar': SICK})
    assert supervisor.state('lidar') is GroupState.STARTING
    supervisor.tick(2.0, {'lidar': HEALTHY})
    assert supervisor.all_running


def test_crash_restarts_after_backoff() -> None:
    """Cikan surec kapatilir, bekleme sonrasi yeniden baslatilir ve sayilir."""
    supervisor, runner = _supervisor()
    supervisor.tick(1.0, {'lidar': HEALTHY})
    runner.alive['lidar'] = False
    messages = supervisor.tick(2.0, {'lidar': HEALTHY})
    assert supervisor.state('lidar') is GroupState.UNHEALTHY and messages
    supervisor.tick(2.1, {'lidar': HEALTHY})
    assert supervisor.state('lidar') is GroupState.RESTARTING
    supervisor.tick(4.0, {'lidar': HEALTHY})
    assert supervisor.state('lidar') is GroupState.RESTARTING
    supervisor.tick(5.2, {'lidar': HEALTHY})
    assert supervisor.state('lidar') is GroupState.STARTING
    assert supervisor.restarts('lidar') == 1 and runner.starts == ['lidar', 'lidar']


def test_hang_is_killed_after_grace() -> None:
    """Sureci yasayan ama saglik kurali bozuk kalan (donmus) grup kapatilir."""
    supervisor, runner = _supervisor()
    supervisor.tick(1.0, {'lidar': HEALTHY})
    supervisor.tick(2.0, {'lidar': SICK})
    supervisor.tick(3.0, {'lidar': SICK})
    assert supervisor.state('lidar') is GroupState.RUNNING and not runner.stops
    supervisor.tick(4.5, {'lidar': SICK})
    assert supervisor.state('lidar') is GroupState.UNHEALTHY
    assert runner.stops == ['lidar'] and 'konu bayat' in supervisor.reason('lidar')


def test_short_glitch_does_not_restart() -> None:
    """Kisa suren saglik bozulmasi grubu dusurmez."""
    supervisor, runner = _supervisor()
    supervisor.tick(1.0, {'lidar': HEALTHY})
    supervisor.tick(2.0, {'lidar': SICK})
    supervisor.tick(3.0, {'lidar': HEALTHY})
    supervisor.tick(6.0, {'lidar': SICK})
    assert supervisor.state('lidar') is GroupState.RUNNING and not runner.stops


def test_startup_timeout_restarts() -> None:
    """Acilis suresinde saglikli olamayan grup yeniden baslatilir."""
    supervisor, _ = _supervisor()
    supervisor.tick(5.0, {'lidar': SICK})
    assert supervisor.state('lidar') is GroupState.STARTING
    supervisor.tick(11.0, {'lidar': SICK})
    assert supervisor.state('lidar') is GroupState.UNHEALTHY


def test_restart_limit_ends_in_failed_until_reset() -> None:
    """Ust uste deneme siniri asilinca grup FAILED olur; operator onayi yeniden dener."""
    supervisor, runner = _supervisor()
    now_s = 0.0
    for _ in range(40):
        now_s += 1.0
        runner.alive['lidar'] = False
        supervisor.tick(now_s, {'lidar': SICK})
        if supervisor.any_failed:
            break
    assert supervisor.state('lidar') is GroupState.FAILED
    assert supervisor.restarts('lidar') == 2
    supervisor.reset_failed(now_s)
    assert supervisor.state('lidar') is GroupState.STARTING


def test_stop_request_is_repeated_until_process_exits() -> None:
    """Kapanmayan surece durdurma istegi her adimda yinelenir (calistirici sertlestirir)."""
    supervisor, runner = _supervisor()
    runner.stop_is_instant = False
    supervisor.tick(1.0, {'lidar': HEALTHY})
    supervisor.tick(2.0, {'lidar': SICK})
    supervisor.tick(5.0, {'lidar': SICK})
    supervisor.tick(6.0, {'lidar': SICK})
    supervisor.tick(7.0, {'lidar': SICK})
    assert supervisor.state('lidar') is GroupState.UNHEALTHY and len(runner.stops) == 3


def test_auto_restart_off_fails_immediately() -> None:
    """auto_restart kapaliysa bozulan grup yeniden baslatilmaz."""
    supervisor, runner = _supervisor(auto_restart=False)
    supervisor.tick(1.0, {'lidar': HEALTHY})
    runner.alive['lidar'] = False
    supervisor.tick(2.0, {'lidar': HEALTHY})
    supervisor.tick(3.0, {'lidar': HEALTHY})
    assert supervisor.state('lidar') is GroupState.FAILED and runner.starts == ['lidar']


def test_stable_run_clears_the_consecutive_counter() -> None:
    """Uzun sure sorunsuz calisan grubun ust uste deneme sayaci sifirlanir."""
    supervisor, runner = _supervisor(stable_s=60.0)
    now_s = 0.0
    for _ in range(5):
        supervisor.tick(now_s + 1.0, {'lidar': HEALTHY})
        supervisor.tick(now_s + 70.0, {'lidar': HEALTHY})
        runner.alive['lidar'] = False
        supervisor.tick(now_s + 71.0, {'lidar': HEALTHY})
        supervisor.tick(now_s + 72.0, {'lidar': HEALTHY})
        supervisor.tick(now_s + 80.0, {'lidar': HEALTHY})
        now_s += 80.0
    assert not supervisor.any_failed and supervisor.restarts('lidar') == 5


def test_sleeping_group_is_not_restarted_and_wakes_after_stop() -> None:
    """Uyutulan grup saglik denetlenmeden kapali kalir; uyandirilinca surec kapaninca acilir."""
    supervisor, runner = _supervisor()
    runner.stop_is_instant = False
    supervisor.tick(1.0, {'lidar': HEALTHY})
    supervisor.sleep('lidar')
    assert supervisor.state('lidar') is GroupState.SLEEPING and not supervisor.all_running
    supervisor.tick(2.0, {'lidar': SICK})
    assert supervisor.state('lidar') is GroupState.SLEEPING
    supervisor.wake('lidar')
    supervisor.tick(3.0, {'lidar': SICK})
    assert runner.starts == ['lidar']
    runner.alive['lidar'] = False
    supervisor.tick(4.0, {'lidar': SICK})
    assert supervisor.state('lidar') is GroupState.STARTING
    assert runner.starts == ['lidar', 'lidar'] and supervisor.restarts('lidar') == 0
    supervisor.tick(5.0, {'lidar': HEALTHY})
    assert supervisor.all_running


def test_wake_ignored_unless_sleeping() -> None:
    """Uyumayan gruba uyandirma bir sey yapmaz."""
    supervisor, runner = _supervisor()
    supervisor.wake('lidar')
    supervisor.tick(1.0, {'lidar': HEALTHY})
    assert supervisor.state('lidar') is GroupState.RUNNING and runner.starts == ['lidar']


def test_on_demand_group_waits_for_wake_and_is_not_required() -> None:
    """Istege bagli grup acilista baslamaz, all_running'i bozmaz, wake ile acilir."""
    supervisor, runner = _supervisor(on_demand=True)
    supervisor.tick(1.0, {})
    assert supervisor.state('lidar') is GroupState.SLEEPING
    assert supervisor.all_running and not runner.starts
    supervisor.wake('lidar')
    supervisor.tick(2.0, {'lidar': SICK})
    assert supervisor.state('lidar') is GroupState.STARTING
    assert supervisor.all_running
    supervisor.tick(3.0, {'lidar': HEALTHY})
    assert supervisor.state('lidar') is GroupState.RUNNING
    supervisor.sleep('lidar')
    supervisor.tick(4.0, {})
    assert supervisor.state('lidar') is GroupState.SLEEPING and not runner.is_alive('lidar')


def test_changed_command_is_used_on_wake() -> None:
    """Degistirilen komut, uyutulup acilan grubun yeni surecinde kullanilir."""
    supervisor, runner = _supervisor()
    commands = []
    runner.start = lambda name, command: commands.append(command)
    supervisor.set_command('lidar', ['y'])
    supervisor.sleep('lidar')
    supervisor.wake('lidar')
    supervisor.tick(1.0, {'lidar': HEALTHY})
    assert commands == [['y']]


def test_rearm_gives_a_running_group_the_startup_grace() -> None:
    """Surec kapanmadan sifirlanan grup bozuk saglikta restart edilmez, iyilesince RUNNING olur."""
    runner = FakeRunner()
    supervisor = Supervisor([GroupConfig('nav', ['x'], startup_grace_s=30.0,
                                         unhealthy_grace_s=2.0)], runner)
    supervisor.start_all(0.0)
    supervisor.tick(1.0, {'nav': HEALTHY})
    assert supervisor.state('nav') is GroupState.RUNNING
    supervisor.rearm('nav', 2.0)
    for now_s in (3.0, 10.0, 25.0):
        supervisor.tick(now_s, {'nav': SICK})
    assert supervisor.state('nav') is GroupState.STARTING and runner.starts == ['nav']
    supervisor.tick(26.0, {'nav': HEALTHY})
    assert supervisor.state('nav') is GroupState.RUNNING
