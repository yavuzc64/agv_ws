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

"""Engelden dolasma yolunun kabul karari (ROS'suz).

Gecici bir engel (gecen insan) icin koridorun obur ucundan dolasilmaz: yeni yol, robotun bulundugu
yerden hedefe kalan eski yoldan max_ratio katindan ya da max_extra_m fazlasindan uzunsa beklenir.
"""

import math
from typing import Sequence, Tuple

Point = Tuple[float, float]


def path_length_m(points: Sequence[Point]) -> float:
    """Kirik cizginin uzunlugunu dondurur.

    Args:
        points: Yol noktalari (x, y) [m].

    Returns:
        Uzunluk [m].
    """
    return sum(math.dist(points[i], points[i + 1]) for i in range(len(points) - 1))


def remaining_length_m(points: Sequence[Point], x_m: float, y_m: float) -> float:
    """Robota en yakin yol noktasindan hedefe kalan uzunlugu dondurur.

    Args:
        points: Yol noktalari (x, y) [m].
        x_m: Robot x [m].
        y_m: Robot y [m].

    Returns:
        Kalan uzunluk [m]; yol bossa 0.
    """
    if not points:
        return 0.0
    nearest = min(range(len(points)), key=lambda i: math.dist(points[i], (x_m, y_m)))
    return math.dist((x_m, y_m), points[nearest]) + path_length_m(points[nearest:])


def is_detour_acceptable(detour_m: float, remaining_m: float, max_ratio: float,
                         max_extra_m: float) -> bool:
    """Dolasma yolu kalan eski yola gore makul mu.

    Args:
        detour_m: Dolasma yolunun uzunlugu [m].
        remaining_m: Eski yolda kalan uzunluk [m].
        max_ratio: En fazla oran.
        max_extra_m: En fazla ek uzunluk [m].

    Returns:
        Iki sinirin ikisini de asmiyorsa True.
    """
    return detour_m <= remaining_m * max_ratio and detour_m <= remaining_m + max_extra_m
