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

"""Robotun asansor bolgesindeki yeri ve oradan cikis programi (ROS'suz).

Kesilen ya da iptal edilen asansor gorevinden sonra robot kabinde, kapi esiginde ya da odada
kalabilir. Burada yeri siniflanir ve yurutucunun mevcut asamalariyla disari cikis dizisi kurulur;
dizi robotun gectigi hatti geri izler.
"""

from dataclasses import dataclass
from enum import Enum
import math
from typing import List, Optional, Sequence, Tuple

from agv_manager.core.elevator_route import STAGE_EXIT_CABIN, stage_route, STAGE_TO_DOOR
from navigation.core.map_bundle import Elevator

Point = Tuple[float, float]

# TAHMIN: kabin noktasi cevresinde ve rota hatlarinin iki yaninda bu uzaklik bolge sayilir.
CABIN_RADIUS_M = 0.70
LINE_HALF_WIDTH_M = 0.45
# TAHMIN: front noktasindan kabine dogru bu kadar ilerlememis robot odadadir (kapi hattinda degil);
# yoksa front'taki robot kabinden cikis asamasiyla kabine sokuluyordu (saha 2026-12-21).
DOORWAY_MIN_ALONG_M = 0.20


class Zone(Enum):
    """Robotun asansore gore yeri."""

    CABIN = 'cabin'
    DOORWAY = 'doorway'
    ROOM = 'room'
    OUTSIDE = 'outside'


@dataclass(frozen=True)
class Position:
    """Siniflama sonucu.

    Attributes:
        zone: Yer.
        door: Ilgili kapi; disaridaysa bos.
        segment: ROOM icin TO_DOOR rotasinda en yakin parca.
    """

    zone: Zone
    door: str = ''
    segment: int = 0


def _segment_distance_m(point: Point, start: Sequence[float], end: Sequence[float]) -> float:
    """Noktanin dogru parcasina uzakligini verir.

    Args:
        point: (x, y) [m].
        start: Parca basi (x, y, ...).
        end: Parca sonu (x, y, ...).

    Returns:
        Uzaklik [m].
    """
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    # Noktanin parca uzerindeki izdusumu, [0, 1] araligina kirpilir.
    fraction = 0.0 if length_squared == 0.0 else max(0.0, min(
        1.0, ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared))
    return math.hypot(point[0] - start[0] - fraction * dx, point[1] - start[1] - fraction * dy)


def _along_m(point: Point, start: Sequence[float], end: Sequence[float]) -> float:
    """Noktanin start'tan end'e dogru dogru uzerindeki ilerlemesini verir.

    Args:
        point: (x, y) [m].
        start: Dogru basi (x, y, ...).
        end: Dogru yonunu veren nokta (x, y, ...).

    Returns:
        Ilerleme [m]; start'in gerisinde negatif.
    """
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_m = math.hypot(dx, dy)
    if length_m == 0.0:
        return 0.0
    return ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_m


def locate(elevator: Elevator, position: Point) -> Position:
    """Robotun asansor bolgesindeki yerini bulur.

    Args:
        elevator: Bulunulan kattaki asansor.
        position: Robot (x, y) [m].

    Returns:
        Yer ve kapi.
    """
    doors = sorted(elevator.landings)
    nearest = min(doors, key=lambda door: math.dist(position, elevator.landings[door].front[:2]))
    if (math.dist(position, elevator.cabin[:2]) <= CABIN_RADIUS_M
            and math.dist(position, elevator.cabin[:2])
            <= math.dist(position, elevator.landings[nearest].front[:2])):
        return Position(Zone.CABIN, nearest)
    for door in doors:
        front = elevator.landings[door].front
        if (_segment_distance_m(position, front, elevator.cabin) <= LINE_HALF_WIDTH_M
                and _along_m(position, front, elevator.cabin) > DOORWAY_MIN_ALONG_M):
            return Position(Zone.DOORWAY, door)
    best = None
    for door in doors:
        landing = elevator.landings[door]
        if landing.door_out is None:
            continue
        poses = stage_route(STAGE_TO_DOOR, landing.front, elevator.cabin, landing.door_out,
                            landing.door_in, landing.route).poses
        for index in range(len(poses) - 1):
            distance_m = _segment_distance_m(position, poses[index], poses[index + 1])
            # Kapi disi noktasina varmis robot odadan cikmistir.
            is_outside = (index == len(poses) - 2
                          and math.dist(position, landing.door_out[:2]) <= LINE_HALF_WIDTH_M)
            if (distance_m <= LINE_HALF_WIDTH_M and not is_outside
                    and (best is None or distance_m < best[0])):
                best = (distance_m, door, index)
    if best is not None:
        return Position(Zone.ROOM, best[1], best[2])
    return Position(Zone.OUTSIDE)


def exit_stages(elevator: Elevator, where: Position,
                exit_door: Optional[str] = None) -> List[Tuple[int, int]]:
    """Bulunulan yerden disari cikmak icin yurutulecek asamalari verir.

    Args:
        elevator: Bulunulan kattaki asansor.
        where: locate sonucu.
        exit_door: Kabinden cikilacak kapi; None ise en yakin kapi.

    Returns:
        (asama, baslangic parcasi) listesi; disaridaysa bos.
    """
    if where.zone is Zone.OUTSIDE:
        return []
    door = exit_door if where.zone is Zone.CABIN and exit_door else where.door
    has_room = elevator.landings[door].door_out is not None
    if where.zone is Zone.ROOM:
        return [(STAGE_TO_DOOR, where.segment)]
    return [(STAGE_EXIT_CABIN, 0)] + ([(STAGE_TO_DOOR, 0)] if has_room else [])
