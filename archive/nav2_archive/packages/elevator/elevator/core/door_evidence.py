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

"""Kapi durumu karari (ROS'suz): coklu kanittan acik / kapali / bilinmiyor.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 10. Kanit yoklugu ASLA "acik" sayilmaz.
Paslanmaz yuzeyde lidar zayiftir; karar etiket agirlikli olur. Giris ve cikis kurallari
farklidir.
"""

from dataclasses import dataclass
from enum import Enum
from typing import Optional


class DoorState(Enum):
    """Kapinin kanita dayali durumu."""

    OPEN = 1
    CLOSED = 2
    UNKNOWN = 3


@dataclass(frozen=True)
class DoorEvidence:
    """Bir andaki kanit seti; None = o kaynak yok ya da gecersiz."""

    lidar_gap_valid: Optional[bool]
    far_tag_visible: Optional[bool]
    helper_said_enter: Optional[bool]
    ride_finished: Optional[bool]


def decide_door_state_for_entry(evidence: DoorEvidence, stable_s: float) -> DoorState:
    """Giris icin kapi durumunu belirler.

    Kural: insan 'Gir' dedi VE (etiket gorunuyor VEYA gecerli lidar).

    Args:
        evidence: Guncel kanit seti.
        stable_s: Kanitin kesintisiz kararli kaldigi sure [s].

    Returns:
        Kapi durumu.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    raise NotImplementedError


def decide_door_state_for_exit(evidence: DoorEvidence, stable_s: float) -> DoorState:
    """Cikis icin kapi durumunu belirler.

    Kural: hareket bitti VE lobi etiketi gorunuyor.

    Args:
        evidence: Guncel kanit seti.
        stable_s: Kanitin kesintisiz kararli kaldigi sure [s].

    Returns:
        Kapi durumu.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): lobi etiketi gorunmuyorsa bekle + HELP mi, yalniz lidarla yavas cikis mi
    # (acik soru 8)
    raise NotImplementedError
