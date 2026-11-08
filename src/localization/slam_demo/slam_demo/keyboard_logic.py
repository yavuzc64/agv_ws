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

"""Klavye tuslarindan surus komutu ve haritalama istegi ureten saf mantik; ROS ve pygame yok.

GECICI DEMO: kol (gamepad) kullanilamazken laptoptan surmek icin; asil haritalama paketi gelince
silinir (docs/DECISION_LOG.md K16). Kontroller kolun mantigiyle ayni: surus her zaman KAPALI
baslar, Enter acar/kapatir. Tus birakilinca komut aninda sifirlanir (olu adam); basili tutulunca
komut yumusakca artar. Pencere odagi kaybolursa surus kapanir.
"""

from dataclasses import dataclass
from typing import Optional

from gamepad_udp_sender.sender_logic import COMMAND_SCALE, Command, STOP


@dataclass(frozen=True)
class Keys:
    """Bir dongudaki tus durumlari.

    Attributes:
        forward: Ileri tusu basili mi.
        backward: Geri tusu basili mi.
        left: Sola donus tusu basili mi.
        right: Saga donus tusu basili mi.
        enable: Surusu acip kapatan tus basili mi.
        disable: Surusu her zaman kapatan tus basili mi.
        pause: Haritalamayi duraklatan tus basili mi.
        resume: Haritalamayi surduren tus basili mi.
        focused: Pencere klavye girdisi aliyor mu.
    """

    forward: bool = False
    backward: bool = False
    left: bool = False
    right: bool = False
    enable: bool = False
    disable: bool = False
    pause: bool = False
    resume: bool = False
    focused: bool = True


def approach(current: float, target: float, step: float) -> float:
    """Gaz veya donus degerini hedefe yumusakca yaklastirir.

    Birakilan tus (hedef 0) ve yon degistirme aninda sifira iner; yalnizca buyume yumusatilir.
    Hizli birakma guvenlik icindir, yavaslamayi surucunun kendi ivme siniri yapar.

    Args:
        current: Su anki deger, -1..1.
        target: Istenen deger, -1..1.
        step: Bu dongude izin verilen en buyuk artis (mutlak deger).

    Returns:
        Yeni deger.
    """
    if target == 0.0:
        return 0.0
    if current * target < 0.0:
        current = 0.0
    if abs(target) <= abs(current):
        return target
    return current + min(step, abs(target) - abs(current)) * (1.0 if target > 0 else -1.0)


class KeyboardState:
    """Surusun acik/kapali durumunu ve yumusatilmis gaz/donusu tutar.

    Attributes:
        enabled: Surus acik mi.
    """

    def __init__(self, ramp_per_s: float, max_stick: float) -> None:
        """Durumu KAPALI baslatir.

        Args:
            ramp_per_s: Tus basiliyken komutun saniyedeki artisi (cubuk orani/s).
            max_stick: Tuslarin verebilecegi en buyuk cubuk orani, 0..1.
        """
        self.ramp_per_s = ramp_per_s
        self.max_stick = max_stick
        self.enabled = False
        self._throttle = 0.0
        self._turn = 0.0
        self._primed = False
        self._enable_was_pressed = False
        self._pause_was_pressed = False
        self._resume_was_pressed = False

    def _remember_edges(self, keys: Keys) -> bool:
        """Ilk cagrida basili tuslari kenar saymaz; sonra kenar var mi bakar.

        Basili tus baslangicta (ornek komutu calistiran Enter) acma sayilmaz, birakilip yeniden
        basilmasi gerekir.

        Args:
            keys: Bu dongunun tus durumlari.

        Returns:
            Surus tusunda yeni bir basis var mi.
        """
        enable_edge = keys.enable and not self._enable_was_pressed and self._primed
        self._enable_was_pressed = keys.enable
        self._primed = True
        return enable_edge

    def update(self, keys: Keys, dt_s: float) -> Command:
        """Bu dongunun komutunu uretir.

        Args:
            keys: Tus durumlari.
            dt_s: Son cagridan beri gecen sure [s].

        Returns:
            Surus kapaliysa STOP, acikken yumusatilmis gaz ve donus.
        """
        enable_edge = self._remember_edges(keys)
        if not keys.focused or keys.disable:
            self.enabled = False
        elif enable_edge:
            self.enabled = not self.enabled
        if not self.enabled:
            self._throttle = 0.0
            self._turn = 0.0
            return STOP
        step = self.ramp_per_s * dt_s
        self._throttle = approach(
            self._throttle, (int(keys.forward) - int(keys.backward)) * self.max_stick, step)
        self._turn = approach(
            self._turn, (int(keys.right) - int(keys.left)) * self.max_stick, step)
        return Command(enable=True, throttle=round(self._throttle * COMMAND_SCALE),
                       turn=round(self._turn * COMMAND_SCALE), boost=False)

    def mapping_request(self, keys: Keys) -> Optional[bool]:
        """Duraklat/devam tuslarinin yeni basisini istege cevirir.

        Args:
            keys: Tus durumlari.

        Returns:
            True duraklat, False devam, None istek yok. Ikisi birden basilirsa duraklat kazanir.
            Pencerede odak yokken istek uretilmez.
        """
        pause_edge = keys.pause and not self._pause_was_pressed
        resume_edge = keys.resume and not self._resume_was_pressed
        self._pause_was_pressed = keys.pause
        self._resume_was_pressed = keys.resume
        if not keys.focused:
            return None
        if pause_edge:
            return True
        return False if resume_edge else None
