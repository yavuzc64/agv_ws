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

"""Ara nokta, yasak bolge mesafesi, sayac sifirlama ve ileri arama testleri."""

import math

from agv_manager.core.nav_task_fsm import Action, Event, NavTaskFsm, TaskConfig, TaskState
from agv_manager.core.recovery_check import front_keepout_m
from agv_manager.core.scan_match import OccupancyMatcher
from agv_manager.core.waypoint_escape import find_waypoint, StallWatch
import numpy as np


def _map(wall_from_x=None):
    """10 x 10 m bos harita; istenirse bu x'ten sonrasi dolu."""
    grid = np.zeros((100, 100), dtype=np.int8)
    if wall_from_x is not None:
        grid[:, int(wall_from_x * 10):] = 100
    return OccupancyMatcher(grid.ravel(), 100, 100, 0.1, 0.0, 0.0, 0.0, 0.25)


def test_stall_watch_fires_only_without_progress():
    """2 m ilerlemeden 60 s gecerse bir kez tetikler; ilerlenirse tetiklemez."""
    watch = StallWatch(10.0, 2.0, 60.0)
    fired = [t for t in range(0, 130, 10) if watch.step(float(t), (1.0, 1.0))]
    assert fired == [60, 120]
    watch.reset()
    assert not any(watch.step(float(t), (t * 0.1, 0.0)) for t in range(0, 130, 10))


def test_waypoint_leads_away_from_goal_and_avoids_keepout():
    """Nokta hedefin ters tarafindadir; orasi yasaksa yana secilir."""
    point = find_waypoint(_map(), None, (5.0, 5.0), (8.0, 5.0))
    assert point[0] < 3.0 and abs(point[1] - 5.0) < 0.2
    keepout = OccupancyMatcher(
        np.where(np.tile(np.arange(100) < 40, (100, 1)), 100, 0).astype(np.int8).ravel(),
        100, 100, 0.1, 0.0, 0.0, 0.0, 0.0)
    side = find_waypoint(_map(), keepout, (5.0, 5.0), (8.0, 5.0))
    assert side[0] >= 4.0


def test_front_keepout_distance_is_measured_from_the_front_edge():
    """On kenardan yasak hucreye mesafe; yoksa ya da icindeyken -1."""
    keepout = _map(wall_from_x=6.0)
    assert math.isclose(front_keepout_m(keepout, (5.0, 5.0, 0.0), 0.6, 0.6), 0.7, abs_tol=0.11)
    assert front_keepout_m(keepout, (5.0, 5.0, math.pi), 0.6, 0.6) == -1.0
    assert front_keepout_m(keepout, (7.0, 5.0, 0.0), 0.6, 0.6) == -1.0


def _driving(**config):
    """Surusteki gorev."""
    task = NavTaskFsm(TaskConfig(recovery_available=True, **config))
    task.handle(Event.GOAL, 0.0)
    task.handle(Event.PLAN_OK, 0.1)
    assert task.state is TaskState.FOLLOW
    return task


def test_via_replans_then_returns_to_goal_and_is_limited():
    """Ara noktaya planlar, varinca hedefe doner; sinir asilinca yardim."""
    task = _driving(max_via=1)
    assert Action.REQUEST_PLAN in task.handle(Event.VIA, 60.0)
    assert task.is_via
    task.handle(Event.PLAN_OK, 61.0)
    assert Action.REQUEST_PLAN in task.handle(Event.FOLLOW_DONE, 70.0)
    assert not task.is_via
    task.handle(Event.PLAN_OK, 71.0)
    assert Action.CALL_HELP in task.handle(Event.VIA, 200.0)


def test_recovery_counters_reset_after_progress():
    """Son kurtarmadan 3 m uzaklasinca sayaclar sifirlanir."""
    task = _driving(recovery_reset_distance_m=3.0)
    task.stuck_recovery_count = 2
    task.note_position(0.0, 0.0)
    task.note_position(2.0, 0.0)
    assert task.stuck_recovery_count == 2
    task.note_position(3.5, 0.0)
    assert task.stuck_recovery_count == 0
