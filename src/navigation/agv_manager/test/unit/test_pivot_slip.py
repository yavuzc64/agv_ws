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

"""PivotSlipDetector birim testleri."""

from agv_manager.core.nav_task_fsm import (
    Action, Event, NavTaskFsm, RecoverReason, TaskConfig, TaskState)
from agv_manager.core.pivot_slip import PivotSlipDetector


def _first_detection_s(wheel, gyro, linear=0.0, hold_s=2.0, duration_s=6.0):
    detector = PivotSlipDetector(0.4, 1.0, hold_s, 0.2, 0.05)
    for index in range(int(duration_s * 20)):
        if detector.step(index * 0.05, linear, wheel, gyro):
            return index * 0.05
    return None


def test_detects_after_window_and_hold():
    """Pencere dolup kosul hold_s surunce bildirilir."""
    assert 2.9 <= _first_detection_s(0.5, 0.05) <= 3.2


def test_no_detection_when_turning_driving_slow_or_disabled():
    """Donen, ilerleyen, yavas donen robotta ve kapaliyken bildirilmez."""
    assert _first_detection_s(0.5, 0.45) is None
    assert _first_detection_s(0.5, 0.05, linear=0.2) is None
    assert _first_detection_s(0.1, 0.0) is None
    assert _first_detection_s(0.5, 0.0, hold_s=0.0) is None


def test_pivot_slip_replaces_turn_recovery_with_stuck_recovery():
    """Donus kurtarmasi patinajdaysa iptal edilir ve takilma kurtarmasi baslar."""
    fsm = NavTaskFsm(TaskConfig(recovery_available=True))
    fsm.handle(Event.GOAL, 0.0)
    fsm.handle(Event.PLAN_OK, 0.1)
    fsm.handle(Event.BOXED_IN, 1.0)
    assert fsm.recover_reason is RecoverReason.BOXED_IN
    actions = fsm.handle(Event.PIVOT_SLIP, 4.0)
    assert actions[0] is Action.CANCEL_RECOVERY
    assert Action.START_RECOVERY in actions
    assert fsm.state is TaskState.RECOVER
    assert fsm.recover_reason is RecoverReason.STUCK


def _strike_task():
    """Sert donus acik, surusteki bir gorev."""
    task = NavTaskFsm(TaskConfig(
        recovery_available=True, turn_strike=True, check_localization=True))
    task.handle(Event.GOAL, 0.0)
    task.handle(Event.LOC_OK, 0.1)
    task.handle(Event.PLAN_OK, 0.2)
    assert task.state is TaskState.FOLLOW
    return task


def test_strike_turn_checks_pose_then_drives_straight_then_checks_again():
    """Patinajda sert donus; konum onayi, duz hamle, konum onayi, yeniden plan."""
    task = _strike_task()
    assert Action.START_RECOVERY in task.handle(Event.PIVOT_SLIP, 1.0)
    assert task.recover_reason is RecoverReason.BOXED_IN
    assert task.handle(Event.PIVOT_SLIP, 2.0) == []
    assert Action.REFINE_LOCALIZATION in task.handle(Event.RECOVER_OK, 3.0)
    assert task.is_strike_check
    assert Action.START_RECOVERY in task.handle(Event.LOC_OK, 4.0)
    assert task.recover_reason is RecoverReason.STRIKE_EXIT
    assert Action.REFINE_LOCALIZATION in task.handle(Event.RECOVER_OK, 5.0)
    task.handle(Event.LOC_OK, 6.0)
    assert Action.REQUEST_PLAN in task.handle(Event.TICK, 30.0)


def test_strike_turn_failure_falls_back_to_rock_and_lost_pose_calls_help():
    """Donulemezse takilma kurtarmasi; konum onaylanmazsa yardim."""
    task = _strike_task()
    task.handle(Event.PIVOT_SLIP, 1.0)
    assert Action.START_RECOVERY in task.handle(Event.RECOVER_FAILED, 2.0)
    assert task.recover_reason is RecoverReason.STUCK

    task = _strike_task()
    task.handle(Event.BOXED_IN, 1.0)
    task.handle(Event.RECOVER_OK, 2.0)
    assert Action.CALL_HELP in task.handle(Event.LOC_LOST, 3.0)
