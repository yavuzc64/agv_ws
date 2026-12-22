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

"""Surec gruplarinin denetimi (ROS'suz): baslat, sagligini izle, bozulani yeniden baslat.

Her grup bir cocuk surectir (genellikle bir `ros2 launch`). Saglik bilgisi disaridan verilir;
bu modul yalniz karar verir. Surecleri baslatip durdurmak ProcessRunner'in isidir.
"""

from dataclasses import dataclass, field
from enum import IntEnum
from typing import Dict, List, Protocol


class GroupState(IntEnum):
    """Grup durumlari; degerler agv_nav_msgs/ManagerState GROUP_* ile aynidir."""

    STOPPED = 0
    STARTING = 1
    RUNNING = 2
    UNHEALTHY = 3
    RESTARTING = 4
    FAILED = 5
    SLEEPING = 6


@dataclass
class GroupConfig:
    """Bir surec grubunun tanimi.

    Attributes:
        name: Grup adi.
        command: Calistirilacak komut ve argumanlari.
        startup_grace_s: Acilista saglikli olmasi icin taninan sure [s].
        unhealthy_grace_s: Calisirken saglik kuralinin bozuk kalabilecegi sure [s].
        max_restarts: Ust uste en fazla yeniden baslatma; asilirsa grup FAILED olur.
        restart_backoff_s: Yeniden baslatmadan once bekleme [s]; her denemede katlanir.
        stable_s: Bu kadar kesintisiz calisan grubun deneme sayaci sifirlanir [s].
        auto_restart: false ise bozulan grup yeniden baslatilmaz, FAILED olur.
        on_demand: true ise grup acilista baslamaz (SLEEPING), wake ile acilir ve
            all_running hesabina girmez.
    """

    name: str
    command: List[str]
    startup_grace_s: float = 30.0
    unhealthy_grace_s: float = 2.0
    max_restarts: int = 3
    restart_backoff_s: float = 3.0
    stable_s: float = 60.0
    auto_restart: bool = True
    on_demand: bool = False


@dataclass
class GroupHealth:
    """Bir grubun o anki sagligi.

    Attributes:
        problems: Bozuk saglik kurallarinin aciklamalari; bos liste saglikli demektir.
    """

    problems: List[str] = field(default_factory=list)

    @property
    def is_healthy(self) -> bool:
        """Hicbir kural bozuk degil mi."""
        return not self.problems


class ProcessRunner(Protocol):
    """Isletim sistemi sureclerini baslatan ve durduran arayuz."""

    def start(self, name: str, command: List[str]) -> None:
        """Grubun surecini baslatir."""

    def request_stop(self, name: str) -> None:
        """Grubun surecini kapatmaya baslar (nazik sinyal, gerekirse sertlesir)."""

    def is_alive(self, name: str) -> bool:
        """Grubun sureci calisiyor mu."""


@dataclass
class _GroupRuntime:
    """Bir grubun calisma zamani durumu."""

    config: GroupConfig
    state: GroupState = GroupState.STOPPED
    since_s: float = 0.0
    unhealthy_since_s: float = -1.0
    consecutive_restarts: int = 0
    total_restarts: int = 0
    reason: str = ''
    wake_requested: bool = False


class Supervisor:
    """Surec gruplarini baslatir, saglik kurallarina gore yeniden baslatir ve sayar."""

    def __init__(self, configs: List[GroupConfig], runner: ProcessRunner) -> None:
        """Denetleyiciyi kurar; surecler start_all ile baslar.

        Args:
            configs: Grup tanimlari, baslatma sirasiyla.
            runner: Surec calistiricisi.
        """
        self._runner = runner
        self._groups: Dict[str, _GroupRuntime] = {
            config.name: _GroupRuntime(config) for config in configs}

    @property
    def names(self) -> List[str]:
        """Grup adlari, tanim sirasiyla."""
        return list(self._groups)

    def state(self, name: str) -> GroupState:
        """Grubun durumunu dondurur.

        Args:
            name: Grup adi.

        Returns:
            Durum.
        """
        return self._groups[name].state

    def restarts(self, name: str) -> int:
        """Grubun acilistan beri yeniden baslatilma sayisini dondurur.

        Args:
            name: Grup adi.

        Returns:
            Sayi.
        """
        return self._groups[name].total_restarts

    def reason(self, name: str) -> str:
        """Grubun son bozulma nedenini dondurur.

        Args:
            name: Grup adi.

        Returns:
            Neden; yoksa bos.
        """
        return self._groups[name].reason

    @property
    def all_running(self) -> bool:
        """Istege bagli olmayan tum gruplar RUNNING mi."""
        return all(group.state is GroupState.RUNNING for group in self._groups.values()
                   if not group.config.on_demand)

    @property
    def any_failed(self) -> bool:
        """FAILED grup var mi."""
        return any(group.state is GroupState.FAILED for group in self._groups.values())

    def start_all(self, now_s: float) -> None:
        """Duran tum gruplari baslatir.

        Args:
            now_s: Tekduze saat [s].
        """
        for group in self._groups.values():
            if group.state is not GroupState.STOPPED:
                continue
            if group.config.on_demand:
                group.state = GroupState.SLEEPING
                group.reason = 'istek bekliyor'
            else:
                self._start(group, now_s)

    def reset_failed(self, now_s: float) -> None:
        """FAILED gruplari operator onayindan sonra yeniden dener.

        Args:
            now_s: Tekduze saat [s].
        """
        for group in self._groups.values():
            if group.state is GroupState.FAILED:
                group.consecutive_restarts = 0
                self._start(group, now_s)

    def rearm(self, name: str, now_s: float) -> None:
        """Calisan grubu surecini kapatmadan yeniden acilis bekleyisine (STARTING) alir.

        Surecin icindeki dugumler bilerek sifirlanirken (harita degisimi) saglik kurali
        bozulur; STARTING suresince acilis payi (startup_grace_s) gecerlidir ve saglikli
        olunca grup yeniden RUNNING olur.

        Args:
            name: Grup adi.
            now_s: Tekduze saat [s].
        """
        group = self._groups[name]
        if group.state is GroupState.RUNNING:
            group.state = GroupState.STARTING
            group.since_s = now_s
            group.unhealthy_since_s = -1.0

    def set_command(self, name: str, command: List[str]) -> None:
        """Grubun komutunu degistirir; sonraki baslatmada gecerli olur.

        Args:
            name: Grup adi.
            command: Yeni komut ve argumanlari.
        """
        self._groups[name].config.command = list(command)

    def sleep(self, name: str) -> None:
        """Grubu bilerek kapatir; uyuyan grup saglik denetimine girmez, yeniden baslatilmaz.

        Args:
            name: Grup adi.
        """
        group = self._groups[name]
        group.state = GroupState.SLEEPING
        group.reason = 'uyutuldu'
        group.wake_requested = False
        self._runner.request_stop(name)

    def wake(self, name: str) -> None:
        """Uyuyan grubu acar; sureci hala kapaniyorsa kapanmasi beklenir.

        Args:
            name: Grup adi.
        """
        group = self._groups[name]
        if group.state is GroupState.SLEEPING:
            group.wake_requested = True

    def tick(self, now_s: float, health: Dict[str, GroupHealth]) -> List[str]:
        """Tum gruplari bir adim ilerletir.

        Args:
            now_s: Tekduze saat [s].
            health: Grup adi -> saglik; eksik grup saglikli sayilmaz.

        Returns:
            Gunluge yazilacak durum degisikligi mesajlari.
        """
        messages: List[str] = []
        for name, group in self._groups.items():
            before = group.state
            self._step(group, now_s, health.get(name, GroupHealth(['saglik bilgisi yok'])))
            if group.state is not before:
                detail = f' ({group.reason})' if group.reason else ''
                messages.append(f'{name}: {before.name} -> {group.state.name}{detail}')
        return messages

    def _start(self, group: _GroupRuntime, now_s: float) -> None:
        """Grubun surecini baslatir ve STARTING durumuna alir.

        Args:
            group: Grup.
            now_s: Tekduze saat [s].
        """
        self._runner.start(group.config.name, group.config.command)
        group.state = GroupState.STARTING
        group.since_s = now_s
        group.unhealthy_since_s = -1.0

    def _mark_unhealthy(self, group: _GroupRuntime, now_s: float, reason: str) -> None:
        """Grubu UNHEALTHY yapar ve surecini kapatmaya baslar.

        Args:
            group: Grup.
            now_s: Tekduze saat [s].
            reason: Bozulma nedeni.
        """
        group.state = GroupState.UNHEALTHY
        group.since_s = now_s
        group.reason = reason
        self._runner.request_stop(group.config.name)

    def _step(self, group: _GroupRuntime, now_s: float, health: GroupHealth) -> None:
        """Bir grubun durum makinesini bir adim ilerletir.

        Args:
            group: Grup.
            now_s: Tekduze saat [s].
            health: Grubun sagligi.
        """
        alive = self._runner.is_alive(group.config.name)
        if group.state is GroupState.STARTING:
            self._step_starting(group, now_s, health, alive)
        elif group.state is GroupState.RUNNING:
            self._step_running(group, now_s, health, alive)
        elif group.state is GroupState.UNHEALTHY:
            self._step_unhealthy(group, now_s, alive)
        elif group.state is GroupState.SLEEPING:
            self._step_sleeping(group, now_s, alive)
        elif group.state is GroupState.RESTARTING and now_s >= group.since_s:
            group.consecutive_restarts += 1
            group.total_restarts += 1
            self._start(group, now_s)

    def _step_starting(self, group: _GroupRuntime, now_s: float, health: GroupHealth,
                       alive: bool) -> None:
        """Bir adim, STARTING: saglikli olunca RUNNING; surec oldu ya da sure dolduysa UNHEALTHY.

        Args:
            group: Grup.
            now_s: Tekduze saat [s].
            health: Grubun sagligi.
            alive: Surec calisiyor mu.
        """
        if not alive:
            self._mark_unhealthy(group, now_s, 'surec acilista cikti')
        elif health.is_healthy:
            group.state = GroupState.RUNNING
            group.since_s = now_s
            group.reason = ''
        elif now_s - group.since_s > group.config.startup_grace_s:
            self._mark_unhealthy(
                group, now_s, 'acilis suresi doldu: ' + ', '.join(health.problems))

    def _step_running(self, group: _GroupRuntime, now_s: float, health: GroupHealth,
                      alive: bool) -> None:
        """Bir adim, RUNNING: surec olurse hemen, kural bozuk kalirsa sure dolunca UNHEALTHY.

        Args:
            group: Grup.
            now_s: Tekduze saat [s].
            health: Grubun sagligi.
            alive: Surec calisiyor mu.
        """
        if not alive:
            self._mark_unhealthy(group, now_s, 'surec cikti')
            return
        if health.is_healthy:
            group.unhealthy_since_s = -1.0
            if now_s - group.since_s > group.config.stable_s:
                group.consecutive_restarts = 0
            return
        if group.unhealthy_since_s < 0.0:
            group.unhealthy_since_s = now_s
        if now_s - group.unhealthy_since_s > group.config.unhealthy_grace_s:
            self._mark_unhealthy(group, now_s, ', '.join(health.problems))

    def _step_sleeping(self, group: _GroupRuntime, now_s: float, alive: bool) -> None:
        """SLEEPING: sureci kapatmayi surdurur; uyandirma istendiyse kapaninca yeniden acar.

        Args:
            group: Grup.
            now_s: Tekduze saat [s].
            alive: Surec calisiyor mu.
        """
        if alive:
            self._runner.request_stop(group.config.name)
            return
        if group.wake_requested:
            group.wake_requested = False
            group.consecutive_restarts = 0
            group.reason = ''
            self._start(group, now_s)

    def _step_unhealthy(self, group: _GroupRuntime, now_s: float, alive: bool) -> None:
        """UNHEALTHY: surec kapaninca yeniden baslatmayi planlar ya da FAILED yapar.

        Args:
            group: Grup.
            now_s: Tekduze saat [s].
            alive: Surec calisiyor mu.
        """
        if alive:
            self._runner.request_stop(group.config.name)
            return
        config = group.config
        if not config.auto_restart or group.consecutive_restarts >= config.max_restarts:
            group.state = GroupState.FAILED
            return
        group.state = GroupState.RESTARTING
        # Ust uste bozulan grubu hizla dondurmek CPU'yu ve gunlugu doldurur; bekleme her
        # denemede katlanir.
        group.since_s = now_s + config.restart_backoff_s * (group.consecutive_restarts + 1)
