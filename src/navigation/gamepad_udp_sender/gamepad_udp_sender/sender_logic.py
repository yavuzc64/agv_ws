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

"""Kol degerlerinden gonderilecek komutu ureten saf mantik; ROS ve giris/cikis yok.

Kontroller eski laptop_gonderici.py ile aynidir: surus tusu (R1) her basista surusu acar veya
kapatir, sol cubuk Y ileri/geri, sag cubuk X donus, L2 basiliyken turbo. Durum her zaman
KAPALI baslar ve kol degerleri yalnizca surus acikken gonderilir. Haritalama tuslari (kare,
yuvarlak) surusten bagimsizdir; yalnizca duraklat/devam istegi uretir.
"""

from dataclasses import dataclass
import math
from typing import Dict, Optional

COMMAND_SCALE = 1000


@dataclass
class Mapping:
    """Kolun tus ve eksen kodlari (evdev kodlari, ornek BTN_TR, ABS_Y).

    Attributes:
        enable_button: Surusu acip kapatan tus.
        stop_button: Surusu her zaman kapatan tus.
        throttle_axis: Ileri/geri ekseni; yukari itince negatif okur.
        turn_axis: Donus ekseni; saga itince pozitif okur.
        boost_axis: Turbo tetigi; birakiliyken -1, tam basiliyken 1 okur.
        mapping_pause_button: Haritalamayi duraklatan tus (kare); None ise yok.
        mapping_resume_button: Haritalamayi surduren tus (yuvarlak); None ise yok.
    """

    enable_button: int
    stop_button: int
    throttle_axis: int
    turn_axis: int
    boost_axis: int
    mapping_pause_button: Optional[int] = None
    mapping_resume_button: Optional[int] = None


@dataclass(frozen=True)
class Command:
    """Tek bir UDP paketine girecek degerler.

    Attributes:
        enable: Surus acik mi.
        throttle: Gaz, -1000..1000, ileri pozitif.
        turn: Donus, -1000..1000, saga pozitif.
        boost: Turbo istegi.
    """

    enable: bool
    throttle: int
    turn: int
    boost: bool


STOP = Command(enable=False, throttle=0, turn=0, boost=False)
# Kol kopunca surus acik kaldiysa gonderilir: udp_teleop silahli kalir, hiz sifir olur.
HOLD = Command(enable=True, throttle=0, turn=0, boost=False)


def apply_deadzone(value: float, deadzone: float) -> float:
    """Olu bolge icini sifirlar, disini yeniden 0..1 araligina olcekler.

    Olcekleme sayesinde komut olu bolgenin kenarinda sifirdan baslar, sicramaz.

    Args:
        value: Eksen orani, -1..1.
        deadzone: Olu bolge genisligi, 0..1.

    Returns:
        Isareti korunmus, olu bolgesi atilmis oran.
    """
    if abs(value) < deadzone:
        return 0.0
    return math.copysign((abs(value) - deadzone) / (1.0 - deadzone), value)


def trigger_fraction(value: float) -> float:
    """Tetik eksenini basilma oranina cevirir.

    Args:
        value: Eksen orani; birakili tetik -1 okur.

    Returns:
        Basilma orani, 0..1.
    """
    return max(0.0, min(1.0, (value + 1.0) / 2.0))


def next_sequence(previous: int, now_ms: int) -> int:
    """Bir sonraki paket sira numarasini verir.

    udp_teleop artmayan sira numarasini tekrar paketi sayip atar. Duvar saati geri
    gitse bile numara artmaya devam eder.

    Args:
        previous: Son gonderilen sira numarasi.
        now_ms: Duvar saati [ms].

    Returns:
        previous'tan buyuk sira numarasi.
    """
    return max(previous + 1, now_ms)


class SenderState:
    """Surusun acik/kapali durumunu tutar ve kol degerlerinden komut uretir.

    Attributes:
        enabled: Surus acik mi.
    """

    def __init__(self, mapping: Mapping, deadzone: float, boost_threshold: float,
                 hold_on_link_loss: bool = False) -> None:
        """Durumu KAPALI baslatir.

        Args:
            mapping: Tus ve eksen numaralari.
            deadzone: Cubuk olu bolgesi, 0..1.
            boost_threshold: Turbonun acildigi tetik basilma orani, 0..1.
            hold_on_link_loss: True ise acik surus kol kopunca kapanmaz; kol donunce cubuk
                nota gelince devam eder. Kullanici surusu kendisi kapatirsa (R1, Options) kapanir.
        """
        self.mapping = mapping
        self.deadzone = deadzone
        self.boost_threshold = boost_threshold
        self.hold_on_link_loss = hold_on_link_loss
        self.enabled = False
        self._held = False
        self._resume_gate = False
        self._enable_was_pressed = False
        self._pause_was_pressed = False
        self._resume_was_pressed = False

    def on_connect(self, buttons: Dict[int, int]) -> None:
        """Yeni baglanan kolda surusu kapali baslatir (kopmada tutulan surus haric).

        Surus veya haritalama tusu baglanti aninda basiliysa bu basis sayilmaz; tus birakilip
        yeniden basilinca gecerli olur. Kopmada tutulan surus acik kalir ama cubuk nota gelene
        kadar sifir hiz gonderilir.

        Args:
            buttons: Kolun baglanti anindaki tus durumlari.
        """
        self._resume_gate = self._held
        self._held = False
        self.enabled = self._resume_gate
        self._enable_was_pressed = bool(buttons.get(self.mapping.enable_button, 0))
        self._pause_was_pressed = self._is_pressed(buttons, self.mapping.mapping_pause_button)
        self._resume_was_pressed = self._is_pressed(buttons, self.mapping.mapping_resume_button)

    @staticmethod
    def _is_pressed(buttons: Dict[int, int], code: Optional[int]) -> bool:
        """Tus tanimliysa ve basiliysa True doner.

        Args:
            buttons: Tus durumlari.
            code: evdev tus kodu; None ise tus yok.

        Returns:
            Tus basili mi.
        """
        return code is not None and bool(buttons.get(code, 0))

    def mapping_request(self, buttons: Dict[int, int]) -> Optional[bool]:
        """Haritalama tuslarinin yeni basilisindan istek uretir.

        Yalnizca basilma ani (kenar) sayilir; basili tutmak tekrar istek gondermez. Iki tus ayni
        anda basilirsa duraklatma kazanir: belirsiz durumda haritaya veri girmemesi tercih edilir.

        Args:
            buttons: Tus durumlari.

        Returns:
            True duraklat, False devam et, None istek yok.
        """
        pause_pressed = self._is_pressed(buttons, self.mapping.mapping_pause_button)
        resume_pressed = self._is_pressed(buttons, self.mapping.mapping_resume_button)
        pause_edge = pause_pressed and not self._pause_was_pressed
        resume_edge = resume_pressed and not self._resume_was_pressed
        self._pause_was_pressed = pause_pressed
        self._resume_was_pressed = resume_pressed
        if pause_edge or (resume_edge and pause_pressed):
            return True
        if resume_edge:
            return False
        return None

    def on_disconnect(self) -> None:
        """Kol kaybinda surusu kapatir; hold_on_link_loss acik ve surus aciksa tutar."""
        self._held = self.hold_on_link_loss and self.enabled
        self.enabled = self._held

    @property
    def is_held(self) -> bool:
        """Kol yokken surus tutuluyor mu."""
        return self._held

    def idle_command(self) -> Command:
        """Kol yokken gonderilecek komut: tutulan surus icin HOLD, aksi halde STOP.

        Returns:
            HOLD ya da STOP.
        """
        return HOLD if self._held else STOP

    def update(self, buttons: Dict[int, int], axes: Dict[int, float]) -> Command:
        """Kol degerlerinden bu dongunun komutunu uretir.

        Args:
            buttons: Tus durumlari.
            axes: Eksen oranlari, -1..1.

        Returns:
            Surus kapaliysa STOP, acikken cubuk ve tetik degerlerinden komut.
        """
        mapping = self.mapping
        enable_pressed = bool(buttons.get(mapping.enable_button, 0))
        if enable_pressed and not self._enable_was_pressed:
            self.enabled = not self.enabled
        self._enable_was_pressed = enable_pressed
        if buttons.get(mapping.stop_button, 0):
            self.enabled = False
        if not self.enabled:
            self._resume_gate = False
            return STOP
        throttle = apply_deadzone(-axes.get(mapping.throttle_axis, 0.0), self.deadzone)
        turn = apply_deadzone(axes.get(mapping.turn_axis, 0.0), self.deadzone)
        if self._resume_gate:
            if throttle != 0.0 or turn != 0.0:
                return HOLD
            self._resume_gate = False
        boost = trigger_fraction(axes.get(mapping.boost_axis, -1.0)) > self.boost_threshold
        return Command(enable=True, throttle=int(throttle * COMMAND_SCALE),
                       turn=int(turn * COMMAND_SCALE), boost=boost)
