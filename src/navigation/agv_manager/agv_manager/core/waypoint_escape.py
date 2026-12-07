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

"""Ayni bolgede kalan goreve ara nokta: tetik ve nokta secimi (ROS'suz)."""

import math
from typing import Optional, Tuple

from agv_manager.core.scan_match import OccupancyMatcher
import numpy as np

Point = Tuple[float, float]


class StallWatch:
    """Konumu aralikla kontrol eder; timeout boyunca distance kadar uzaklasilmadiysa bildirir."""

    def __init__(self, period_s: float, distance_m: float, timeout_s: float) -> None:
        """Ayarlari alir.

        Args:
            period_s: Kontrol araligi [s].
            distance_m: Ilerleme sayilan uzaklik [m].
            timeout_s: Tetik suresi [s]; 0 = kapali.
        """
        self.period_s, self.distance_m, self.timeout_s = period_s, distance_m, timeout_s
        self.reset()

    def reset(self) -> None:
        """Referans konumu unutur."""
        self._anchor: Optional[Point] = None
        self._since_s = 0.0
        self._checked_s = float('-inf')

    def step(self, now_s: float, position: Point) -> bool:
        """Bir olcum isler.

        Args:
            now_s: Tekduze saat [s].
            position: Robot konumu (map) [m].

        Returns:
            Ayni bolgede timeout_s doldiysa True (bir kez; sayac yenilenir).
        """
        if self.timeout_s <= 0.0 or now_s - self._checked_s < self.period_s:
            return False
        self._checked_s = now_s
        if self._anchor is None or math.dist(self._anchor, position) > self.distance_m:
            self._anchor, self._since_s = position, now_s
            return False
        if now_s - self._since_s < self.timeout_s:
            return False
        self._since_s = now_s
        return True


def find_waypoint(matcher: OccupancyMatcher, keepout: Optional[OccupancyMatcher],
                  robot: Point, goal: Point, skip: int = 0) -> Optional[Point]:
    """Hedeften uzaklastiran, duz cizgiyle ulasilabilen bos bir nokta secer.

    Adaylar hedefin ters yarisindadir; hedefe tam ters olan ve uzak olan once denenir.

    Args:
        matcher: Harita eslestiricisi.
        keepout: Yasak bolge maskesi.
        robot: Robot konumu [m].
        goal: Hedef konumu [m].
        skip: Atlanacak gecerli aday sayisi (ikinci denemede baska yon).

    Returns:
        Nokta; uygun aday yoksa None.
    """
    away = math.atan2(robot[1] - goal[1], robot[0] - goal[0])
    found = []
    for offset in (0, 30, -30, 60, -60, 90, -90):
        angle = away + math.radians(offset)
        for radius_m in (3.0, 2.5, 2.0):
            along = np.arange(0.3, radius_m + 1e-9, matcher.resolution_m)
            xs = robot[0] + along * math.cos(angle)
            ys = robot[1] + along * math.sin(angle)
            if keepout is not None and keepout.is_occupied(xs, ys).any():
                continue
            if matcher.is_free(xs, ys).all() and matcher.can_stand(xs[-1:], ys[-1:])[0]:
                found.append((float(xs[-1]), float(ys[-1])))
                break
    if not found:
        return None
    return found[min(skip, len(found) - 1)]
