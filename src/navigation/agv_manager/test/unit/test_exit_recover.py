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

"""Kabin cikisi takilma kurtarmasi (geri cekil, hizalan, yeniden dene) testleri."""
from types import SimpleNamespace

from agv_manager.nodes import elevator_executor as ex


class _Log:
    def warn(self, _text):
        pass

    def info(self, _text):
        pass


class _Pub:
    def publish(self, _msg):
        pass


class _Fake:
    """ElevatorExecutor'un kurtarma icin kullandigi kucuk yuzey."""

    def __init__(self, position=(0.0, 0.0)):
        self.cmd_pub = _Pub()
        self.position = position
        self.finished = []
        self.params = {'exit_recover_max': 3, 'exit_recover_back_m': 0.5,
                       'escape_speed_mps': 0.1, 'exit_align_back_m': 0.3}

    def _now_s(self):
        return 10.0

    def _odom_xy(self):
        return self.position

    def _odom_yaw_rad(self):
        return 0.0

    def get_logger(self):
        return _Log()

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def _number(self, name):
        return float(self.params[name])

    def _finish(self, _job, success, _reason, message):
        self.finished.append((success, message))


def _job():
    handle = SimpleNamespace(request=SimpleNamespace(stage=2))
    return ex._Job(handle, [], [], None, 0, 0.0)


def test_stall_backs_off_and_retargets():
    """Takilma: geri cekilir, hak artar, kapi yeniden aranir."""
    fake, job = _Fake(), _job()
    job.lidar_drive_m = 0.8
    ex.ElevatorExecutor._recover_exit(fake, job, 'takildi')
    assert job.lidar_state == 'back'
    assert job.lidar_back_m == 0.5            # azami geri cekilme siniri
    assert job.lidar_recoveries == 1 and job.lidar_retarget and not job.lidar_give_up
    assert not fake.finished


def test_exhausted_backs_into_cabin_then_fails():
    """Hak bitince son geri cekilmeden sonra asama basarisiz biter."""
    fake, job = _Fake(), _job()
    job.lidar_drive_m = 0.4
    job.lidar_recoveries = 3
    ex.ElevatorExecutor._recover_exit(fake, job, 'takildi')
    assert job.lidar_give_up and job.lidar_state == 'back' and not fake.finished
    fake.position = (-0.6, 0.0)                   # geri cekilme bitmis
    ex.ElevatorExecutor._lidar_align(fake, job)
    assert fake.finished and not fake.finished[0][0]
    assert 'kabin icinde' in fake.finished[0][1]


def test_no_room_to_back_retries_in_place_or_fails():
    """Geri cekilecek yol yoksa yerinde dener; hak bitince biter."""
    fake, job = _Fake(), _job()
    ex.ElevatorExecutor._recover_exit(fake, job, 'takildi')
    assert job.lidar_state == 'align' and job.lidar_recoveries == 1
    job.lidar_recoveries = 3
    ex.ElevatorExecutor._recover_exit(fake, job, 'takildi')
    assert fake.finished and not fake.finished[0][0]


def test_retarget_restarts_door_search_after_alignment():
    """Hizalamadan sonra kapi aramasi bastan baslar."""
    fake, job = _Fake(), _job()
    job.lidar_retarget = True
    job.lidar_locks = 2
    job.lidar_target_yaw = 1.0
    ex.ElevatorExecutor._start_or_retarget(fake, job)
    assert job.lidar_state == 'turn' and job.lidar_locks == 0
    assert job.lidar_target_yaw is None and not job.lidar_retarget


def test_exhausted_alignment_stops_instead_of_driving():
    """Hizalama hakki bitince robot capraz surmez, operatore donulur."""
    fake, job = _Fake(), _job()
    fake.params.update(exit_approach_max_deg=8.0, exit_align_max_count=2)
    fake._wall_heading_rad = lambda: -0.33
    job.lidar_state, job.lidar_aligns = 'align', 2
    ex.ElevatorExecutor._lidar_align(fake, job)
    assert fake.finished and not fake.finished[0][0]
    assert 'hizalanamadi' in fake.finished[0][1]


def test_alignment_is_disabled_at_ninety_degrees():
    """Sinir 90 derece iken olculen aci ne olursa olsun robot hizalanmak icin donmez."""
    fake, job = _Fake(), _job()
    fake.params.update(exit_approach_max_deg=90.0, exit_align_max_count=2)
    fake._wall_heading_rad = lambda: 1.2
    fake._start_or_retarget = lambda _job: setattr(_job, 'lidar_state', 'drive')
    job.lidar_state = 'align'
    ex.ElevatorExecutor._lidar_align(fake, job)
    assert job.lidar_state == 'drive' and job.lidar_aligns == 0
