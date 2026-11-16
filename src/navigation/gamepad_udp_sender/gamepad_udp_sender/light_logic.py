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

"""Isik cubugu rengini secen saf mantik; ROS ve giris/cikis yok.

Iki profil vardir. Surus profili (haritalama oturumu yokken): kirmizi kapali, yesil acik, mor
turbo. Haritalama profili (/mapping/state bir kez geldiyse): surus kapaliyken yine kirmizi, acikken
renk haritalama durumunu gosterir: haritaliyorsa nefes alip veren renk, duraklatildiysa sabit renk,
durum bilinmiyorsa hizli yanip sonme. Cevap beklenen bir istek varken hedef durumun rengi hizli
yanip soner.
"""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

Color = Tuple[int, int, int]
OFF: Color = (0, 0, 0)

MAPPING_ACTIVE = 'mapping'
MAPPING_PAUSED = 'paused'
MAPPING_UNKNOWN = 'unknown'
MAPPING_STATES = (MAPPING_ACTIVE, MAPPING_PAUSED, MAPPING_UNKNOWN)
"""/mapping/state degerleri; arsivdeki slam_demo/mapping_pause.py ile ayni olmali."""


@dataclass(frozen=True)
class Palette:
    """Renkler ve animasyon ayarlari.

    Attributes:
        disabled: Surus kapali.
        enabled: Surus acik (surus profili).
        boost: Turbo basili (surus profili).
        mapping: Haritaliyor; nefes animasyonuyla gosterilir.
        paused: Haritalama duraklatildi; sabit.
        unknown: Haritalama durumu bilinmiyor; yanip soner.
        breath_period_s: Nefes animasyonunun periyodu [s].
        breath_min: Nefesin en dusuk parlaklik orani, 0..1.
        blink_hz: Bilinmeyen durumun yanip sonme sikligi [Hz].
        pending_blink_hz: Cevap beklenirken yanip sonme sikligi [Hz].
    """

    disabled: Color
    enabled: Color
    boost: Color
    mapping: Color
    paused: Color
    unknown: Color
    breath_period_s: float = 2.0
    breath_min: float = 0.2
    blink_hz: float = 4.0
    pending_blink_hz: float = 8.0


def scale(color: Color, fraction: float) -> Color:
    """Rengin parlakligini oranla carpar.

    Args:
        color: Kirmizi, yesil, mavi.
        fraction: Parlaklik orani, 0..1.

    Returns:
        Olceklenmis renk.
    """
    fraction = max(0.0, min(1.0, fraction))
    return (int(round(color[0] * fraction)), int(round(color[1] * fraction)),
            int(round(color[2] * fraction)))


def breathe(color: Color, now_s: float, period_s: float, minimum: float) -> Color:
    """Rengi kosinus egrisiyle yavasca soldurup parlatir.

    Args:
        color: Tam parlaklikta renk.
        now_s: Su anki zaman [s].
        period_s: Bir nefesin suresi [s].
        minimum: En dusuk parlaklik orani, 0..1.

    Returns:
        Bu andaki renk.
    """
    # 0.5 - 0.5 cos: t=0'da 0, yarim periyotta 1; yumusak, sicramasiz bir dalga.
    wave = 0.5 - 0.5 * math.cos(2.0 * math.pi * now_s / period_s)
    return scale(color, minimum + (1.0 - minimum) * wave)


def blink(color: Color, now_s: float, frequency_hz: float) -> Color:
    """Rengi verilen siklikta yakip sondurur (yarim periyot acik).

    Args:
        color: Acikken renk.
        now_s: Su anki zaman [s].
        frequency_hz: Yanip sonme sikligi [Hz].

    Returns:
        Bu andaki renk; sonukken OFF.
    """
    return color if (now_s * frequency_hz) % 1.0 < 0.5 else OFF


def drive_color(enabled: bool, boost: bool, palette: Palette) -> Color:
    """Surus profilinin rengini verir.

    Args:
        enabled: Surus acik mi.
        boost: Turbo basili mi.
        palette: Renkler.

    Returns:
        Renk.
    """
    if not enabled:
        return palette.disabled
    return palette.boost if boost else palette.enabled


def mapping_state_color(state: str, now_s: float, palette: Palette) -> Color:
    """Haritalama durumunun rengini (animasyon dahil) verir.

    Args:
        state: MAPPING_STATES'ten biri; bilinmeyen deger MAPPING_UNKNOWN sayilir.
        now_s: Su anki zaman [s].
        palette: Renkler.

    Returns:
        Renk.
    """
    if state == MAPPING_ACTIVE:
        return breathe(palette.mapping, now_s, palette.breath_period_s, palette.breath_min)
    if state == MAPPING_PAUSED:
        return palette.paused
    return blink(palette.unknown, now_s, palette.blink_hz)


def choose_color(enabled: bool, boost: bool, mapping_state: Optional[str],
                 pending_target: Optional[str], now_s: float, palette: Palette) -> Color:
    """Isik cubugunun bu andaki rengini secer.

    Args:
        enabled: Surus acik mi.
        boost: Turbo basili mi.
        mapping_state: Haritalama durumu; None ise haritalama oturumu yok (surus profili).
        pending_target: Cevabi beklenen istegin hedef durumu; yoksa None.
        now_s: Su anki zaman [s].
        palette: Renkler.

    Returns:
        Renk.
    """
    if mapping_state is None:
        return drive_color(enabled, boost, palette)
    if not enabled:
        return palette.disabled
    if pending_target is not None:
        target = palette.paused if pending_target == MAPPING_PAUSED else palette.mapping
        return blink(target, now_s, palette.pending_blink_hz)
    return mapping_state_color(mapping_state, now_s, palette)
