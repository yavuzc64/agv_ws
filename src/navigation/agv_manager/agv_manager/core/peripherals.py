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

"""Sistem modundan isik ve siren komutunu secen tablo (ROS'suz).

Cevre birimlerine komut yalniz agv_manager'dan gider; bu modul hangi modda ne gosterilecegini
tek yerde tutar.
"""

from dataclasses import dataclass
from typing import Dict

from agv_manager.core.system_fsm import Mode


@dataclass(frozen=True)
class PeripheralCommand:
    """Bir mod icin cevre birimi komutu.

    Attributes:
        light: plc_driver isik adi (red, green, blue, white, off, red+green ...).
        buzzer: Siren calsin mi.
    """

    light: str
    buzzer: bool


class PeripheralTable:
    """Mod -> isik/siren eslemesi."""

    def __init__(self, lights: Dict[str, str], buzzer_modes: Dict[str, bool]) -> None:
        """Tabloyu parametrelerden kurar.

        Args:
            lights: Mod adi (kucuk harf, ornek 'idle') -> isik adi.
            buzzer_modes: Mod adi -> siren calsin mi.

        Raises:
            ValueError: Bir modun isigi tanimli degilse.
        """
        self._commands: Dict[Mode, PeripheralCommand] = {}
        for mode in Mode:
            key = mode.name.lower()
            if key not in lights:
                raise ValueError(f'{key} modu icin isik tanimli degil')
            self._commands[mode] = PeripheralCommand(lights[key], buzzer_modes.get(key, False))

    def select(self, mode: Mode) -> PeripheralCommand:
        """Modun komutunu dondurur.

        Args:
            mode: Sistem modu.

        Returns:
            Isik ve siren komutu.
        """
        return self._commands[mode]
