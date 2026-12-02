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

"""Sistem modu secimini ve cevre birimi tablosunu denetler (ROS gerekmez)."""

from agv_manager.core.nav_task_fsm import TaskState
from agv_manager.core.peripherals import PeripheralTable
from agv_manager.core.system_fsm import (
    BLOCKING_MODES, Mode, SUSPENDING_MODES, SystemFsm, SystemInputs, TaskPolicy)
import pytest


def _inputs(running: bool = True, failed: bool = False, teleop: bool = False,
            task: TaskState = TaskState.NONE, elevator: bool = False) -> SystemInputs:
    """Varsayilanlari saglikli olan girdi uretir."""
    return SystemInputs(running, failed, teleop, task, elevator_active=elevator)


def test_boot_until_all_groups_run_then_idle() -> None:
    """Gruplar ilk kez acilana kadar BOOT, sonra IDLE."""
    fsm = SystemFsm()
    assert fsm.update(_inputs(running=False)) is Mode.BOOT
    assert fsm.update(_inputs()) is Mode.IDLE


def test_group_loss_after_boot_is_fault() -> None:
    """Acilistan sonra dusen grup FAULT verir; kol da FAULT'u asmaz."""
    fsm = SystemFsm()
    fsm.update(_inputs())
    assert fsm.update(_inputs(running=False, teleop=True)) is Mode.FAULT
    assert fsm.update(_inputs()) is Mode.IDLE


def test_teleop_overrides_autonomy() -> None:
    """Kol komutu tazeyken mod MANUAL'dir."""
    fsm = SystemFsm()
    assert fsm.update(_inputs(teleop=True, task=TaskState.FOLLOW)) is Mode.MANUAL


def test_task_states_map_to_modes() -> None:
    """Gorev durumu NAVIGATING ve RECOVERING modlarini belirler."""
    fsm = SystemFsm()
    assert fsm.update(_inputs(task=TaskState.BLOCKED)) is Mode.NAVIGATING
    assert fsm.update(_inputs(task=TaskState.RECOVER)) is Mode.RECOVERING
    assert fsm.update(_inputs(task=TaskState.SETTLE)) is Mode.RECOVERING
    assert fsm.update(_inputs(task=TaskState.DONE)) is Mode.IDLE


def test_help_latches_until_acknowledged() -> None:
    """Yardim cagrisi operator onayina kadar surer; ilk neden korunur."""
    fsm = SystemFsm()
    fsm.request_help('kurtarma basarisiz')
    fsm.request_help('baska')
    assert fsm.update(_inputs()) is Mode.HELP and fsm.help_reason == 'kurtarma basarisiz'
    assert fsm.acknowledge() and not fsm.acknowledge()
    assert fsm.update(_inputs()) is Mode.IDLE


def test_failed_group_calls_help() -> None:
    """Yeniden baslatilamayan grup yardim cagirir."""
    fsm = SystemFsm()
    assert fsm.update(_inputs(running=False, failed=True)) is Mode.HELP


def test_peripheral_table_needs_every_mode() -> None:
    """Her modun isigi tanimli olmalidir; siren yalniz isaretli modda calar."""
    lights = {mode.name.lower(): 'green' for mode in Mode}
    lights['help'] = 'red'
    table = PeripheralTable(lights, {'help': True})
    assert table.select(Mode.HELP).light == 'red' and table.select(Mode.HELP).buzzer
    assert not table.select(Mode.IDLE).buzzer
    del lights['fault']
    with pytest.raises(ValueError):
        PeripheralTable(lights, {})


def test_manual_fault_boot_suspend_latched_help_cancels() -> None:
    """Kol, ariza ve acilis gorevi askiya alir; kilitli yardim cagrisi iptal eder."""
    assert set(SUSPENDING_MODES) == {Mode.BOOT, Mode.MANUAL, Mode.FAULT}
    assert set(SUSPENDING_MODES) <= set(BLOCKING_MODES)
    fsm = SystemFsm()
    fsm.update(_inputs())
    fsm.update(_inputs(teleop=True))
    assert fsm.task_policy() is TaskPolicy.SUSPEND
    fsm.request_help('kurtarma basarisiz')
    fsm.update(_inputs())
    assert fsm.task_policy() is TaskPolicy.CANCEL
    fsm.acknowledge()
    fsm.update(_inputs())
    assert fsm.task_policy() is TaskPolicy.RUN


def test_motor_power_loss_is_unlatched_help_that_suspends() -> None:
    """Motor gucu kesikken HELP (kirmizi), uyuyan gruplar FAULT gostermez, gorev askiya alinir."""
    fsm = SystemFsm()
    fsm.update(_inputs())
    lost = SystemInputs(False, False, False, TaskState.SUSPENDED, motor_power_lost=True)
    assert fsm.update(lost) is Mode.HELP
    assert fsm.task_policy() is TaskPolicy.SUSPEND and fsm.help_reason == ''
    waking = SystemInputs(False, False, False, TaskState.SUSPENDED, waking_up=True)
    assert fsm.update(waking) is Mode.BOOT
    assert fsm.task_policy() is TaskPolicy.SUSPEND
    assert fsm.update(_inputs(task=TaskState.SUSPENDED)) is Mode.NAVIGATING


def test_suspended_task_shows_navigating_after_manual() -> None:
    """Kol birakilinca askidaki gorev NAVIGATING gosterir (devam beklenirken)."""
    fsm = SystemFsm()
    fsm.update(_inputs())
    assert fsm.update(_inputs(teleop=True, task=TaskState.SUSPENDED)) is Mode.MANUAL
    assert fsm.update(_inputs(task=TaskState.SUSPENDED)) is Mode.NAVIGATING


def test_held_task_is_idle_and_resumable() -> None:
    """Bekletilen gorevde mod IDLE'dir (operator eylemi kabul edilir); kol yine MANUAL yapar."""
    fsm = SystemFsm()
    held = SystemInputs(True, False, False, TaskState.SUSPENDED, task_held=True)
    assert fsm.update(held) is Mode.IDLE
    manual = SystemInputs(True, False, True, TaskState.SUSPENDED, task_held=True)
    assert fsm.update(manual) is Mode.MANUAL


def test_elevator_mode_ranks_below_manual_and_above_idle() -> None:
    """Asansor modu bos moddan once gelir; kol, ariza ve yardim ondan once gelir."""
    fsm = SystemFsm()
    fsm.update(_inputs())
    assert fsm.update(_inputs(elevator=True)) is Mode.ELEVATOR
    assert fsm.update(_inputs(elevator=True, teleop=True)) is Mode.MANUAL
    assert fsm.update(_inputs(elevator=True, running=False)) is Mode.FAULT
    assert fsm.update(_inputs()) is Mode.IDLE


def test_elevator_mode_blocks_goals_but_does_not_cancel_tasks() -> None:
    """Asansor modunda yeni hedef reddedilir; mod suren goreve iptal ya da askiya alma dayatmaz."""
    fsm = SystemFsm()
    fsm.update(_inputs())
    fsm.update(_inputs(elevator=True))
    assert Mode.ELEVATOR in BLOCKING_MODES and Mode.ELEVATOR not in SUSPENDING_MODES
    assert fsm.task_policy() is TaskPolicy.RUN
