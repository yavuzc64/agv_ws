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

"""system_stats ve state_view saf yardimcilarini denetler (ROS gerekmez)."""

import math
from pathlib import Path
from types import SimpleNamespace

from agv_console.core import building_view as building_view_module
from agv_console.core.state_view import (
    downsample, pose_uncertainty, quaternion_from_yaw, TaskHistory, yaw_from_quaternion)
from agv_console.core.system_stats import (
    cpu_percent, memory_percent, parse_cpu_times, SystemStats)
import pytest
import yaml

STAT = 'cpu  100 0 100 700 100 0 0 0 0 0\ncpu0 1 1 1 1 1 0 0 0 0 0\n'
MEMINFO = 'MemTotal:        8000000 kB\nMemFree:  100 kB\nMemAvailable:    2000000 kB\n'


def test_parse_cpu_times_counts_idle_and_iowait() -> None:
    """Bosta sayaci idle ve iowait toplamidir; toplam tum alanlardir."""
    assert parse_cpu_times(STAT) == (800, 1000)


def test_cpu_percent_between_two_readings() -> None:
    """Iki okuma arasinda 100 birimin 25'i is ise yuzde 25 cikar; bos aralik 0 verir."""
    assert cpu_percent((800, 1000), (875, 1100)) == pytest.approx(25.0)
    assert cpu_percent((800, 1000), (800, 1000)) == 0.0


def test_memory_percent_uses_available() -> None:
    """Kullanilan bellek, toplam ile kullanilabilir arasindaki farktir."""
    assert memory_percent(MEMINFO) == pytest.approx(75.0)
    assert memory_percent('') == 0.0


def test_system_stats_reads_files_and_survives_missing(tmp_path: Path) -> None:
    """Dosyalardan okur; dosya yoksa None doner."""
    stat, meminfo = tmp_path / 'stat', tmp_path / 'meminfo'
    stat.write_text(STAT)
    meminfo.write_text(MEMINFO)
    stats = SystemStats(str(stat), str(meminfo))
    assert stats.read() == {'cpu_percent': 0.0, 'memory_percent': 75.0}
    stat.write_text('cpu  125 0 100 775 100 0 0 0 0 0\n')
    assert stats.read()['cpu_percent'] == pytest.approx(25.0)
    assert SystemStats(str(tmp_path / 'yok'), str(meminfo)).read()['cpu_percent'] is None


def test_downsample_keeps_endpoints_and_limit() -> None:
    """Seyreltilen yol sinira uyar, ilk ve son nokta kalir; kisa yol aynen doner."""
    points = [(float(index), 0.0) for index in range(1000)]
    result = downsample(points, 50)
    assert len(result) == 50 and result[0] == [0.0, 0.0] and result[-1] == [999.0, 0.0]
    assert downsample(points[:3], 50) == [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]


def test_yaw_round_trip_and_uncertainty() -> None:
    """Yon kuaterniyon turu gidip gelir; kovaryanstan std cikar."""
    z, w = quaternion_from_yaw(1.2)
    assert yaw_from_quaternion(z, w) == pytest.approx(1.2)
    covariance = [0.0] * 36
    covariance[0], covariance[7], covariance[35] = 0.09, 0.16, 0.04
    xy_std, yaw_std = pose_uncertainty(covariance)
    assert xy_std == pytest.approx(math.sqrt(0.25)) and yaw_std == pytest.approx(0.2)


def test_task_history_records_done_failed_and_cancelled() -> None:
    """Gorev basinda kayit baslar; DONE, FAILED ve NONE (iptal) sonuclari gecmise girer."""
    history = TaskHistory()
    history.update(0.0, 0, (0.0, 0.0))
    history.update(1.0, 1, (2.0, 3.0))
    history.update(2.0, 2, (2.0, 3.0))
    history.update(11.0, 8, (2.0, 3.0))
    history.update(12.0, 1, (5.0, 5.0))
    history.update(20.0, 9, (5.0, 5.0))
    history.update(21.0, 2, (6.0, 6.0))
    history.update(25.0, 0, (6.0, 6.0))
    entries = history.entries()
    assert [entry['result'] for entry in entries] == ['CANCELLED', 'FAILED', 'DONE']
    assert entries[2]['goal'] == [2.0, 3.0] and entries[2]['duration_s'] == 10.0


def test_building_view_lists_floors_and_elevator_stops(tmp_path, monkeypatch) -> None:
    """Kat adresleri terminal isaretiyle, asansorler oncelik sirasiyla ve katlariyla verilir."""
    (tmp_path / 'building.yaml').write_text(yaml.safe_dump({
        'floors': {'2': {'map_id': 'ust', 'terminals': []},
                   '-1': {'map_id': 'alt', 'terminals': ['Sarj']}},
        'elevators': {'b': {'priority': 5}}}))
    address = SimpleNamespace(address_id='s1', name='Sarj', room='')
    lifts = [SimpleNamespace(elevator_id=key, landings={'a': None}) for key in ('a', 'b')]
    monkeypatch.setattr(building_view_module, 'load_bundle', lambda root, map_id: SimpleNamespace(
        map_id=map_id, addresses=[address], elevators=lifts))
    view = building_view_module.building_view(str(tmp_path))
    assert [entry['floor'] for entry in view['floors']] == ['-1', '2']
    assert view['floors'][0]['addresses'][0]['terminal'] is True
    assert view['floors'][1]['addresses'][0]['terminal'] is False
    assert [item['id'] for item in view['elevators']] == ['b', 'a']
    assert [stop['floor'] for stop in view['elevators'][0]['stops']] == ['-1', '2']
