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

"""Yasak bolge icinde ya da dibinde kalan robot icin duz cikis noktasi (ROS'suz).

Global planlayici govde merkezi yasak hucreye yakinken yol uretemez. Bu durumda en yakin cikis
noktasi bulunur; yola o noktaya duz bir parca eklenir ve planlama oradan baslar. Yalniz yasak
bolge tetikler: duvarlar cikisi sinirlar ama kendileri cikis baslatmaz.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

from agv_manager.core.scan_match import OccupancyMatcher
import numpy as np

Point = Tuple[float, float]

RADIUS_STEP_M = 0.05
ANGLE_COUNT = 72
START_SKIP_M = 0.15
"""Parcanin bu kadarlik basinda duvar payi aranmaz: robot duvara yakin duruyor olabilir."""


@dataclass(frozen=True)
class ExitRules:
    """Cikis aramasinin uzakliklari [m].

    Attributes:
        trigger_m: Merkez yasak hucreye bundan yakinsa cikis gerekir.
        clearance_m: Cikis noktasinin yasak hucreye en az uzakligi.
        wall_m: Cikis noktasinin haritadaki dolu ya da bilinmeyen hucreye en az uzakligi.
        corridor_m: Cikis parcasi boyunca duvardan en az uzaklik.
        max_m: Cikis noktasinin en buyuk uzakligi.
    """

    trigger_m: float = 0.38
    clearance_m: float = 0.45
    wall_m: float = 0.40
    corridor_m: float = 0.30
    max_m: float = 2.0


def _disc(radius_m: float, step_m: float) -> np.ndarray:
    """Yaricap icindeki ornek kaymalarini (N, 2) dondurur."""
    axis = np.arange(-radius_m, radius_m + 1e-9, step_m)
    grid = np.stack(np.meshgrid(axis, axis), axis=-1).reshape(-1, 2)
    return grid[np.hypot(grid[:, 0], grid[:, 1]) <= radius_m + 1e-9]


def is_near_keepout(keepout: OccupancyMatcher, point: Point, radius_m: float) -> bool:
    """Noktanin radius icinde yasak hucre olup olmadigini dondurur.

    Args:
        keepout: Yasak bolge maskesi.
        point: (x, y) [m] (map).
        radius_m: Uzaklik [m].

    Returns:
        Yasak hucre varsa True.
    """
    disc = _disc(radius_m, keepout.resolution_m / 2.0) + point
    return bool(keepout.is_occupied(disc[:, 0], disc[:, 1]).any())


def find_exit(keepout: OccupancyMatcher, world: OccupancyMatcher, start: Point, goal: Point,
              rules: ExitRules) -> Optional[Point]:
    """En yakin cikis noktasini bulur; esit uzaklikta hedefe yakin olan secilir.

    Args:
        keepout: Yasak bolge maskesi.
        world: Statik harita.
        start: Robot merkezi (x, y) [m].
        goal: Hedef (x, y) [m].
        rules: Uzakliklar.

    Returns:
        Cikis noktasi; uygun nokta yoksa None.
    """
    wall = _disc(rules.wall_m, world.resolution_m / 2.0)
    corridor = _disc(rules.corridor_m, world.resolution_m / 2.0)
    angles = np.linspace(0.0, 2.0 * math.pi, ANGLE_COUNT, endpoint=False)
    for radius_m in np.arange(RADIUS_STEP_M, rules.max_m + 1e-9, RADIUS_STEP_M):
        ring = np.stack((np.cos(angles), np.sin(angles)), axis=-1) * radius_m + start
        for index in np.argsort(np.hypot(*(ring - goal).T)):
            candidate = (float(ring[index, 0]), float(ring[index, 1]))
            if is_near_keepout(keepout, candidate, rules.clearance_m):
                continue
            around = wall + candidate
            if not world.is_free(around[:, 0], around[:, 1]).all():
                continue
            along = straight_points(start, candidate, RADIUS_STEP_M)
            swept = [corridor + point for point in along
                     if math.dist(point, start) > START_SKIP_M]
            if swept:
                cells = np.concatenate(swept)
                if not world.is_free(cells[:, 0], cells[:, 1]).all():
                    continue
            return candidate
    return None


def straight_points(start: Point, end: Point, step_m: float) -> List[Point]:
    """Iki nokta arasini en fazla step araliklarla, uclar dahil boler.

    Args:
        start: Ilk nokta [m].
        end: Son nokta [m].
        step_m: En buyuk aralik [m].

    Returns:
        Noktalar.
    """
    count = max(int(math.ceil(math.dist(start, end) / step_m - 1e-9)), 1)
    return [(start[0] + (end[0] - start[0]) * i / count,
             start[1] + (end[1] - start[1]) * i / count) for i in range(count + 1)]
