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

"""Sistem modunu secen mantik (ROS'suz): robotu kimin surdugu ve sistemin sagligi."""

from dataclasses import dataclass
from enum import Enum, IntEnum

from agv_manager.core.nav_task_fsm import ACTIVE_STATES, TaskState


class Mode(IntEnum):
    """Sistem modlari; degerler agv_nav_msgs/ManagerState MODE_* ile aynidir."""

    BOOT = 0
    IDLE = 1
    MANUAL = 2
    NAVIGATING = 3
    RECOVERING = 4
    HELP = 5
    FAULT = 6
    ELEVATOR = 7


BLOCKING_MODES = (Mode.BOOT, Mode.MANUAL, Mode.HELP, Mode.FAULT, Mode.ELEVATOR)
"""Otonom gorevin yurutulemedigi modlar: yeni hedef reddedilir. ELEVATOR'da Nav2 gorevi yoktur
(asansor asamasini yurutucu surer); yeni hedef asansor bitene ya da iptal edilene kadar bekler."""

SUSPENDING_MODES = (Mode.BOOT, Mode.MANUAL, Mode.FAULT)
"""Suren gorevin iptal edilmeyip askiya alindigi modlar; mod kalkinca gorev surer. BOOT gorevle
yalniz motor gucu geri gelip uyuyan gruplar acilirken gorulur. Kilitli yardim cagrisi (HELP)
gorevi iptal eder; motor gucu kesilmesinin HELP'i ise askiya alir (task_policy)."""


class TaskPolicy(Enum):
    """Modun suren goreve etkisi."""

    RUN = 'run'
    SUSPEND = 'suspend'
    CANCEL = 'cancel'


@dataclass
class SystemInputs:
    """Mod secimine giren anlik bilgiler.

    Attributes:
        all_groups_running: Tum surec gruplari RUNNING mi.
        any_group_failed: Deneme siniri asilmis (FAILED) grup var mi.
        teleop_active: Kol komutu taze mi.
        task_state: Navigasyon gorevinin durumu.
        motor_power_lost: E-stop motoru ve surucuyu kesti (teker verisi yok, surucu dugumu canli).
        waking_up: Motor gucu geldi, uyutulan gruplar aciliyor.
        task_held: Gorev bekletiliyor; mod IDLE olur ve operator eylemi kabul edilir.
        elevator_active: Asansor asamasi suruyor ya da operator onayi bekleniyor.
    """

    all_groups_running: bool
    any_group_failed: bool
    teleop_active: bool
    task_state: TaskState
    motor_power_lost: bool = False
    waking_up: bool = False
    task_held: bool = False
    elevator_active: bool = False


class SystemFsm:
    """Sistem modunu oncelik sirasiyla secer; yardim cagrisini operator onayina kadar kilitler.

    Attributes:
        mode: Son secilen mod.
        help_reason: Yardim cagrisinin nedeni; cagri yoksa bos.
    """

    def __init__(self) -> None:
        """Makineyi BOOT modunda kurar."""
        self.mode = Mode.BOOT
        self.help_reason = ''
        self._has_booted = False

    def request_help(self, reason: str) -> None:
        """Yardim cagrisini kilitler; ilk neden korunur.

        Args:
            reason: Cagri nedeni.
        """
        if not self.help_reason:
            self.help_reason = reason

    def acknowledge(self) -> bool:
        """Operator onayi: yardim kilidini acar.

        Returns:
            Acik bir cagri var miydi.
        """
        had_request = bool(self.help_reason)
        self.help_reason = ''
        return had_request

    def update(self, inputs: SystemInputs) -> Mode:
        """Girdilerden modu secer.

        Oncelik: yardim (kilitli) > motor gucu kesik (HELP, kilitsiz) > acilis > ariza > kol >
        asansor > kurtarma > navigasyon > bos. Kol arizadan sonra gelir: surucu grubu yokken kol da
        robotu suremez. Motor gucu kesikken uyutulan gruplar FAULT gostermez; guc gelip gruplar
        acilirken mod BOOT olur.

        Args:
            inputs: Anlik bilgiler.

        Returns:
            Secilen mod.
        """
        if inputs.any_group_failed:
            self.request_help('surec grubu yeniden baslatilamadi')
        if inputs.all_groups_running:
            self._has_booted = True
        if self.help_reason or inputs.motor_power_lost:
            self.mode = Mode.HELP
        elif not inputs.all_groups_running:
            is_booting = not self._has_booted or inputs.waking_up
            self.mode = Mode.BOOT if is_booting else Mode.FAULT
        elif inputs.teleop_active:
            self.mode = Mode.MANUAL
        elif inputs.task_held:
            self.mode = Mode.IDLE
        elif inputs.elevator_active:
            self.mode = Mode.ELEVATOR
        elif inputs.task_state in (TaskState.RECOVER, TaskState.SETTLE, TaskState.RELOCALIZE):
            self.mode = Mode.RECOVERING
        elif inputs.task_state in ACTIVE_STATES:
            self.mode = Mode.NAVIGATING
        else:
            self.mode = Mode.IDLE
        return self.mode

    def task_policy(self) -> TaskPolicy:
        """Son secilen modun suren goreve etkisini dondurur.

        Returns:
            RUN, SUSPEND ya da CANCEL.
        """
        if self.mode is Mode.ELEVATOR:
            return TaskPolicy.RUN
        is_motor_help = self.mode is Mode.HELP and not self.help_reason
        if self.mode in SUSPENDING_MODES or is_motor_help:
            return TaskPolicy.SUSPEND
        if self.mode in BLOCKING_MODES:
            return TaskPolicy.CANCEL
        return TaskPolicy.RUN
