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

"""Bolge takibi (ROS'suz): robot kapi cizgisine gore nerede.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 7.4/3 ve 8.2. Durum robotun ne yapmaya
calistigidir, bolge sensore gore nerede oldugudur; kesintiden sonra devam noktasi bolgeye gore
secilir.
Footprint raf eniyle (0.64 m) alinir.
"""

from enum import Enum
from typing import Sequence, Tuple

Point = Tuple[float, float]


class Zone(Enum):
    """Robotun kapi cizgisine gore bolgesi."""

    LOBBY = 1
    THRESHOLD = 2
    INSIDE = 3
    UNKNOWN = 4


def classify_zone(footprint_door_frame: Sequence[Point]) -> Zone:
    """Footprint kose noktalarinin kapi cercevesindeki konumundan bolgeyi bulur.

    Args:
        footprint_door_frame: Footprint koseleri; x kapidan iceri yon, kapi cizgisi x = 0 [m].

    Returns:
        Bolge; tum koseler bir tarafta degilse THRESHOLD, kestirim guvenilmezse UNKNOWN.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    raise NotImplementedError
