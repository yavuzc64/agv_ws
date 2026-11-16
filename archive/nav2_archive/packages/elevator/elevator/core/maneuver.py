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

"""Manevra fazlari ve taahhut kurali (ROS'suz): giris, ortalama + donus, cikis.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 7.3 (E6, E7, E13) ve 8. Taahhut durumunda iptal
ya da duraklatma, robot guvenli bolgeye (tamamen iceride ya da disarida) varincaya kadar ertelenir.
Adimlar gorece komut degil, kabin cercevesinde hedef kosul olarak tanimlanir (yeniden
baslatilabilir).
"""

from enum import Enum

from elevator.core.zones import Zone


class ManeuverPhase(Enum):
    """Manevra fazi."""

    IDLE = 0
    ENTER = 1
    CENTER_AND_TURN = 2
    EXIT = 3


def is_commitment_phase(phase: ManeuverPhase) -> bool:
    """Faz taahhut durumu mu; ise iptal ertelenir.

    Args:
        phase: Mevcut faz.

    Returns:
        Taahhut fazlarinda True.
    """
    return phase in (ManeuverPhase.ENTER, ManeuverPhase.CENTER_AND_TURN, ManeuverPhase.EXIT)


def can_apply_cancel_now(phase: ManeuverPhase, zone: Zone) -> bool:
    """Iptal ya da duraklatma simdi uygulanabilir mi.

    Args:
        phase: Mevcut faz.
        zone: Robotun bolgesi.

    Returns:
        Taahhut disinda ya da guvenli bolgedeyse True.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): guvenli bolge tanimi: tamamen LOBBY ya da tamamen INSIDE
    raise NotImplementedError
