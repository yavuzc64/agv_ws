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

"""ROS'suz cikis mantigi: isik komutunu renk cikislarina cevirir, buzzer'i aralikli caldirir."""

from typing import NamedTuple

TOKEN_SEPARATOR = '+'
CHANNEL_NAMES = ('red', 'green', 'blue')
WHITE = 'white'
OFF = 'off'


class Light(NamedTuple):
    """Uc renk cikisinin istenen durumu."""

    red: bool
    green: bool
    blue: bool


def parse_light(text: str) -> Light:
    """Isik komutunu cikis durumlarina cevirir.

    Gecerli adlar red, green, blue, white (uc renk birden) ve off'tur; renkler '+' ile
    birlestirilir (ornek red+green). Buyuk/kucuk harf ve bosluk onemsizdir.

    Args:
        text: Komut metni.

    Returns:
        Cikis durumlari.

    Raises:
        ValueError: Bos, bilinmeyen ad iceriyorsa ya da off baska adla birlesmisse.
    """
    tokens = [token.strip().lower() for token in text.split(TOKEN_SEPARATOR)]
    if OFF in tokens:
        if len(tokens) != 1:
            raise ValueError(f'off baska renkle birlesmez: {text!r}')
        return Light(False, False, False)
    enabled = set()
    for token in tokens:
        if token == WHITE:
            enabled.update(CHANNEL_NAMES)
        elif token in CHANNEL_NAMES:
            enabled.add(token)
        else:
            raise ValueError(
                f'bilinmeyen isik adi {token!r}; gecerli: red, green, blue, white, off '
                f"('{TOKEN_SEPARATOR}' ile birlestirilir)")
    return Light(*(name in enabled for name in CHANNEL_NAMES))


class BuzzerPulse:
    """Istek surdukce buzzer'i sinirli sure caldirip susturur; kesintisiz otmesine izin vermez."""

    def __init__(self, on_s: float, off_s: float) -> None:
        """Calma ve susma surelerini alir.

        Args:
            on_s: Bir turda calma suresi [s].
            off_s: Calmadan sonraki zorunlu susma [s].
        """
        self.on_s = on_s
        self.period_s = on_s + off_s
        self.start_s = None

    def sample(self, is_requested: bool, now_s: float) -> bool:
        """Bobinin o anki degerini verir.

        Istek kesilip tur bitmeden yeniden gelirse yeni tur baslamaz; boylece sik mod degisimi
        susma suresini atlatamaz.

        Args:
            is_requested: Buzzer isteniyor mu.
            now_s: Monoton zaman [s].

        Returns:
            Buzzer calsin mi.
        """
        if not is_requested:
            return False
        if self.start_s is None or now_s - self.start_s >= self.period_s:
            self.start_s = now_s
        return now_s - self.start_s < self.on_s
