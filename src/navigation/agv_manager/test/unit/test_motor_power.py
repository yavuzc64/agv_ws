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

"""Motor gucu kesilmesi tespitini sahte saatle denetler (ROS gerekmez)."""

from agv_manager.core.motor_power import (
    MotorEvent, MotorInputs, MotorPowerConfig, MotorPowerMonitor, MotorState)

NEVER = float('-inf')


def _monitor() -> MotorPowerMonitor:
    """Varsayilan surelerle kurulmus izleyici dondurur."""
    config = MotorPowerConfig(detect_s=1.0, restore_s=1.0, sleep_after_s=60.0,
                              startup_grace_s=20.0)
    return MotorPowerMonitor(config, 0.0)


def _inputs(last_odom_s: float, driver_alive: bool = True,
            groups_running: bool = True) -> MotorInputs:
    """Girdi uretir."""
    return MotorInputs(driver_alive, last_odom_s, groups_running)


def test_boot_without_odom_waits_for_grace() -> None:
    """Acilista teker verisi hic gelmediyse bekleme dolana kadar guc kesik sayilmaz."""
    monitor = _monitor()
    assert monitor.step(10.0, _inputs(NEVER)) is MotorEvent.NONE
    assert monitor.step(21.0, _inputs(NEVER)) is MotorEvent.LOST
    assert monitor.is_lost


def test_stale_odom_with_dead_driver_is_a_crash_not_power_loss() -> None:
    """Surucu dugumu yoksa veri susmasi motor gucu sayilmaz (cokme, grup yeniden baslatir)."""
    monitor = _monitor()
    assert monitor.step(5.0, _inputs(1.0, driver_alive=False)) is MotorEvent.NONE
    assert monitor.state is MotorState.OK


def test_short_loss_restores_without_sleeping() -> None:
    """Kisa kesinti: LOST, veri restore_s boyunca taze gelince RESTORED."""
    monitor = _monitor()
    assert monitor.step(10.0, _inputs(8.0)) is MotorEvent.LOST
    assert monitor.step(30.0, _inputs(30.0)) is MotorEvent.NONE
    assert monitor.step(30.5, _inputs(30.5)) is MotorEvent.NONE
    assert monitor.step(31.0, _inputs(31.0)) is MotorEvent.RESTORED
    assert monitor.state is MotorState.OK


def test_long_loss_sleeps_then_wakes_then_awake() -> None:
    """Uzun kesinti gruplari uyutur; guc gelince uyandirir, gruplar calisinca OK olur."""
    monitor = _monitor()
    monitor.step(10.0, _inputs(8.0))
    assert monitor.step(69.0, _inputs(8.0)) is MotorEvent.NONE
    assert monitor.step(70.0, _inputs(8.0)) is MotorEvent.SLEEP
    assert monitor.is_lost and 'uyutuldu' in monitor.message
    monitor.step(500.0, _inputs(500.0))
    assert monitor.step(501.0, _inputs(501.0)) is MotorEvent.WAKE
    assert monitor.is_waking and not monitor.is_lost
    assert monitor.step(510.0, _inputs(510.0, groups_running=False)) is MotorEvent.NONE
    assert monitor.step(520.0, _inputs(520.0)) is MotorEvent.AWAKE
    assert monitor.state is MotorState.OK


def test_loss_while_waking_goes_back_to_lost() -> None:
    """Gruplar acilirken guc yeniden kesilirse LOST olur ve sayac bastan baslar."""
    monitor = _monitor()
    monitor.step(10.0, _inputs(8.0))
    monitor.step(70.0, _inputs(8.0))
    monitor.step(100.0, _inputs(100.0))
    monitor.step(101.0, _inputs(101.0))
    assert monitor.step(105.0, _inputs(101.5, groups_running=False)) is MotorEvent.LOST
    assert monitor.step(164.0, _inputs(101.5)) is MotorEvent.NONE
    assert monitor.step(165.0, _inputs(101.5)) is MotorEvent.SLEEP


def test_sleep_disabled_with_zero() -> None:
    """sleep_after_s 0 ise gruplar uyutulmaz."""
    monitor = MotorPowerMonitor(MotorPowerConfig(sleep_after_s=0.0), 0.0)
    monitor.step(30.0, _inputs(25.0))
    assert monitor.step(10000.0, _inputs(25.0)) is MotorEvent.NONE
    assert monitor.state is MotorState.LOST
