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
silinir (docs/DECISION_LOG.md K16). Surus her zaman KAPALI baslar, Enter acar/kapatir. Tus
basiliyken komut hemen tam degerdedir, birakilinca hemen sifirlanir (olu adam); yumusatma yoktur,
ivmeyi surucu kendi siniriyla uygular. Pencere odagi kaybolursa surus kapanir.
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


class KeyboardState:
    """Surusun acik/kapali durumunu tutar ve tuslardan komut uretir.

    Attributes:
        enabled: Surus acik mi.
    """

    def __init__(self, max_throttle: float, turn_in_place: float, turn_moving: float) -> None:
        """Durumu KAPALI baslatir.

        Donus iki ayri tavana sahiptir: udp_teleop ileri giderken donusu yumusatir (turn_factor),
        yerinde donusu yumusatmaz; tek tavan ya yerinde donusu cok hizli ya giderken donusu cok
        zayif yapar.

        Args:
            max_throttle: Ileri/geri tusunun verdigi cubuk orani, 0..1.
            turn_in_place: Gaz yokken donus tusunun verdigi cubuk orani, 0..1.
            turn_moving: Gaz varken donus tusunun verdigi cubuk orani, 0..1.
        """
        self.max_throttle = max_throttle
        self.turn_in_place = turn_in_place
        self.turn_moving = turn_moving
        self.enabled = False
        self._primed = False
        self._enable_was_pressed = False
        self._pause_was_pressed = False
        self._resume_was_pressed = False

    def _enable_edge(self, keys: Keys) -> bool:
        """Surus tusunda yeni bir basis olup olmadigina bakar.

        Ilk cagrida basili tus kenar sayilmaz: komutu calistiran Enter pencere acilirken basiliysa
        surus acilmaz, tusun birakilip yeniden basilmasi gerekir.

        Args:
            keys: Bu dongunun tus durumlari.

        Returns:
            Yeni basis var mi.
        """
        edge = keys.enable and not self._enable_was_pressed and self._primed
        self._enable_was_pressed = keys.enable
        self._primed = True
        return edge

    def update(self, keys: Keys) -> Command:
        """Bu dongunun komutunu uretir.

        Args:
            keys: Tus durumlari.

        Returns:
            Surus kapaliysa STOP, acikken tuslarin verdigi gaz ve donus.
        """
        enable_edge = self._enable_edge(keys)
        if not keys.focused or keys.disable:
            self.enabled = False
        elif enable_edge:
            self.enabled = not self.enabled
        if not self.enabled:
            return STOP
        throttle = (int(keys.forward) - int(keys.backward)) * self.max_throttle
        turn_limit = self.turn_moving if throttle != 0.0 else self.turn_in_place
        turn = (int(keys.right) - int(keys.left)) * turn_limit
        return Command(enable=True, throttle=round(throttle * COMMAND_SCALE),
                       turn=round(turn * COMMAND_SCALE), boost=False)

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
