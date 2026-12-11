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

"""Kabin doluluk karari (ROS'suz): beklenen derinlik bos degilse robot girmez.

Yalniz on dilimdeki lidar bosluguna bakilir (elevator_approach.front_clearance_m); eksenin
disinda duran bir engel bu denetimle gorulmeyebilir.
"""

from enum import Enum
import math
from typing import Optional, Tuple

Point = Tuple[float, float]

# TAHMIN: nokta ve olcum hatasi payi.
DEFAULT_TOLERANCE_M = 0.20


class Cabin(Enum):
    """Kabin karari."""

    EMPTY = 'empty'
    OCCUPIED = 'occupied'
    UNKNOWN = 'unknown'


def required_clearance_m(position: Point, cabin: Point, stop_clearance_m: float,
                         tolerance_m: float = DEFAULT_TOLERANCE_M) -> float:
    """Kabine girebilmek icin govdenin onunde olmasi gereken en az boslugu verir.

    Args:
        position: Robot (x, y) [m], asansor onunde kabine bakarken.
        cabin: Kabin noktasi (x, y) [m].
        stop_clearance_m: Binis sonunda duvarla birakilan mesafe [m].
        tolerance_m: Hata payi [m].

    Returns:
        Gereken bosluk [m].
    """
    return max(0.0, math.dist(position, cabin) + stop_clearance_m - tolerance_m)


def judge(clearance_m: Optional[float], required_m: float) -> Cabin:
    """Olculen on boslugu gerekenle karsilastirir.

    Args:
        clearance_m: Govde on kenarindan ilk engele mesafe [m]; olculemediyse None.
        required_m: Gereken bosluk [m].

    Returns:
        Karar.
    """
    if clearance_m is None:
        return Cabin.UNKNOWN
    return Cabin.EMPTY if clearance_m >= required_m else Cabin.OCCUPIED


def is_entry_short(position: Point, cabin: Point,
                   tolerance_m: float = DEFAULT_TOLERANCE_M) -> bool:
    """Soyler: binis kabin noktasina varmadan mi durdu (icerisi dolu olabilir).

    Args:
        position: Robot (x, y) [m].
        cabin: Kabin noktasi (x, y) [m].
        tolerance_m: Varis sayilan uzaklik [m].

    Returns:
        Kabin noktasina uzaksa True.
    """
    return math.dist(position, cabin) > tolerance_m
