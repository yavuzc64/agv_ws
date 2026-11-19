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

"""Motor gucu kesilmesinin tespiti (ROS'suz): e-stop motoru ve Roboteq surucusunu birlikte keser.

Guc kesilince seri baglanti duser ve /wheel_odom susar; roboteq_driver dugumu ise ayakta kalip
saniyede bir yeniden baglanmayi dener. Bu yuzden "dugum canli ama teker verisi bayat" motor
gucu kesik demektir. Dugum hic yoksa bu bir cokmedir; onu grup denetimi (yeniden baslatma) ele
alir.

Gecisler: OK -> LOST (veri bayat) -> SLEEPING (uzun surdu, gruplar uyutulur) -> WAKING (veri geri
geldi, gruplar aciliyor) -> OK. LOST'tan veri donerse dogrudan OK.
"""

from dataclasses import dataclass
from enum import Enum, IntEnum


class MotorState(IntEnum):
    """Motor gucunun durumu."""

    OK = 0
    LOST = 1
    SLEEPING = 2
    WAKING = 3


class MotorEvent(Enum):
    """Bir adimda olusan gecis; dugum buna gore eylem yapar."""

    NONE = 'none'
    LOST = 'lost'          # pozu kaydet, gorevi askiya al
    SLEEP = 'sleep'        # gruplari uyut
    RESTORED = 'restored'  # uyutmadan once geri geldi
    WAKE = 'wake'          # uyuyan gruplari ac
    AWAKE = 'awake'        # tum gruplar yeniden calisiyor


@dataclass
class MotorPowerConfig:
    """Tespit ayarlari.

    Attributes:
        detect_s: Teker verisi bu kadar bayatsa guc kesik sayilir [s].
        restore_s: Verinin geri geldi sayilmasi icin kesintisiz tazelik suresi [s].
        sleep_after_s: Kesinti bu kadar surerse gruplar uyutulur [s]; 0 ise uyutulmaz.
        startup_grace_s: Acilista teker verisi hic gelmediyse beklenecek sure [s].
    """

    detect_s: float = 1.0
    restore_s: float = 1.0
    sleep_after_s: float = 60.0
    startup_grace_s: float = 20.0


@dataclass
class MotorInputs:
    """Bir adimin girdileri.

    Attributes:
        driver_alive: roboteq_driver ROS grafinda mi.
        last_odom_s: Son teker verisinin tekduze zamani [s]; hic gelmediyse eksi sonsuz.
        groups_running: Tum surec gruplari RUNNING mi.
    """

    driver_alive: bool
    last_odom_s: float
    groups_running: bool


class MotorPowerMonitor:
    """Teker verisinin tazeligine bakarak motor gucunun kesilip geldigini izler.

    Attributes:
        config: Ayarlar.
        state: Gecerli durum.
    """

    def __init__(self, config: MotorPowerConfig, now_s: float) -> None:
        """Izleyiciyi OK durumunda kurar.

        Args:
            config: Ayarlar.
            now_s: Tekduze saat [s]; acilis beklemesi buradan sayilir.
        """
        self.config = config
        self.state = MotorState.OK
        self._created_s = now_s
        self._since_s = now_s
        self._fresh_since_s = float('-inf')

    @property
    def is_lost(self) -> bool:
        """Motor gucu kesik mi (uyutulmus olsa da)."""
        return self.state in (MotorState.LOST, MotorState.SLEEPING)

    @property
    def is_waking(self) -> bool:
        """Guc geri geldi ve uyuyan gruplar aciliyor mu."""
        return self.state is MotorState.WAKING

    @property
    def message(self) -> str:
        """Operatore gosterilecek kisa durum; OK iken bos."""
        return {
            MotorState.OK: '',
            MotorState.LOST: 'motor gucu kesik (e-stop?): teker verisi yok',
            MotorState.SLEEPING: 'motor gucu kesik: navigasyon ve lokalizasyon uyutuldu',
            MotorState.WAKING: 'motor gucu geldi: gruplar aciliyor',
        }[self.state]

    def step(self, now_s: float, inputs: MotorInputs) -> MotorEvent:
        """Bir adim ilerler.

        Args:
            now_s: Tekduze saat [s].
            inputs: Girdiler.

        Returns:
            Olusan gecis; yoksa NONE.
        """
        is_stale = self._is_stale(now_s, inputs.last_odom_s)
        has_returned = self._has_returned(now_s, is_stale)
        if self.state is MotorState.OK:
            if inputs.driver_alive and is_stale:
                return self._enter(MotorState.LOST, now_s, MotorEvent.LOST)
        elif self.state is MotorState.LOST:
            if has_returned:
                return self._enter(MotorState.OK, now_s, MotorEvent.RESTORED)
            sleep_after_s = self.config.sleep_after_s
            if sleep_after_s > 0.0 and now_s - self._since_s >= sleep_after_s:
                return self._enter(MotorState.SLEEPING, now_s, MotorEvent.SLEEP)
        elif self.state is MotorState.SLEEPING:
            if has_returned:
                return self._enter(MotorState.WAKING, now_s, MotorEvent.WAKE)
        elif inputs.driver_alive and is_stale:
            # Gruplar acilirken guc yeniden kesildi: sayac bastan baslar, sure dolunca yine
            # uyutulur.
            return self._enter(MotorState.LOST, now_s, MotorEvent.LOST)
        elif inputs.groups_running:
            return self._enter(MotorState.OK, now_s, MotorEvent.AWAKE)
        return MotorEvent.NONE

    def _is_stale(self, now_s: float, last_odom_s: float) -> bool:
        """Teker verisi bayat mi; acilista hic gelmediyse bekleme dolana kadar bayat sayilmaz.

        Args:
            now_s: Tekduze saat [s].
            last_odom_s: Son teker verisinin zamani [s].

        Returns:
            Bayatsa True.
        """
        if last_odom_s == float('-inf'):
            return now_s - self._created_s > self.config.startup_grace_s
        return now_s - last_odom_s > self.config.detect_s

    def _has_returned(self, now_s: float, is_stale: bool) -> bool:
        """Veri restore_s boyunca kesintisiz taze mi.

        Args:
            now_s: Tekduze saat [s].
            is_stale: Bu adimda veri bayat mi.

        Returns:
            Geri geldiyse True.
        """
        if is_stale:
            self._fresh_since_s = float('-inf')
            return False
        if self._fresh_since_s == float('-inf'):
            self._fresh_since_s = now_s
        return now_s - self._fresh_since_s >= self.config.restore_s

    def _enter(self, state: MotorState, now_s: float, event: MotorEvent) -> MotorEvent:
        """Yeni duruma gecer.

        Args:
            state: Yeni durum.
            now_s: Tekduze saat [s].
            event: Dondurulecek gecis.

        Returns:
            event.
        """
        self.state = state
        self._since_s = now_s
        self._fresh_since_s = float('-inf')
        return event
