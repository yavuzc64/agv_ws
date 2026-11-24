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

"""Hedefin bir gecidin odasinda olup olmadigina gore gecit rotasi secimi (ROS'suz).

Gecit zaten robotun gecebilecegi kapiya konur ve cogu durumda zorunlu gecittir (kullanici,
2026-11-24); bu yuzden karar basittir: hedef gecidin "oda" tarafindaki bolgedeyse ve robot orada
degilse girilir; robot odadaysa ve hedef disindaysa cikilir. Oda tarafi gecidin room_side
ozelligidir (a ya da b, varsayilan b); bolge yol ekseni boyunca reach_m ve yanlara lateral_m
uzanan dikdortgendir. Plan Faz 21.
"""

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

from agv_manager.core.field_mode import is_point_in_polygon

Pose = Tuple[float, float, float]


@dataclass
class GateCrossing:
    """Secilen gecis.

    Attributes:
        gate_id: Gecit kimligi.
        name: Gecit adi.
        entry: Giris ucu (x, y, yaw); yon cikis ucuna bakar.
        exit_pose: Cikis ucu (x, y, yaw); yon giris yonundedir.
        is_entering: True ise oda disindan odaya girilir.
    """

    gate_id: str
    name: str
    entry: Pose
    exit_pose: Pose
    is_entering: bool


def axis_coordinates(point: Tuple[float, float], end_a: Pose,
                     end_b: Pose) -> Tuple[float, float]:
    """Noktanin gecit eksenine gore (boyuna, yanal) koordinatini verir.

    Eksen A'dan B'ye, orijin A ile B'nin ortasidir; boyuna B tarafinda pozitiftir.

    Args:
        point: (x, y) [m].
        end_a: A ucu.
        end_b: B ucu.

    Returns:
        (boyuna [m], sola pozitif yanal [m]).
    """
    length = math.hypot(end_b[0] - end_a[0], end_b[1] - end_a[1])
    ux, uy = (end_b[0] - end_a[0]) / length, (end_b[1] - end_a[1]) / length
    rx = point[0] - (end_a[0] + end_b[0]) / 2.0
    ry = point[1] - (end_a[1] + end_b[1]) / 2.0
    return rx * ux + ry * uy, ux * ry - uy * rx


def is_in_room(point: Tuple[float, float], gate) -> bool:
    """Noktanin gecidin oda bolgesinde olup olmadigini soyler.

    Args:
        point: (x, y) [m].
        gate: map_bundle.Gate (end_a, end_b, room_side, reach_m, lateral_m).

    Returns:
        Oda bolgesindeyse True.
    """
    along, lateral = axis_coordinates(point, gate.end_a, gate.end_b)
    depth = along if gate.room_side == 'b' else -along
    return 0.0 < depth <= gate.reach_m and abs(lateral) <= gate.lateral_m


def _facing_pose(source: Pose, target: Pose) -> Pose:
    """Kaynak ucu, hedef uca bakacak yonle dondurur.

    Args:
        source: Kaynak uc.
        target: Hedef uc.

    Returns:
        (x, y, yon).
    """
    return source[0], source[1], math.atan2(target[1] - source[1], target[0] - source[0])


def plan_crossing(start: Tuple[float, float], goal: Tuple[float, float],
                  gates: Sequence) -> Optional[GateCrossing]:
    """Baslangic ve hedefe gore gerekli gecidi secer; gerekmiyorsa None.

    Birden fazla gecit varsa listedeki ilk eslesen secilir.

    Args:
        start: Robotun (x, y) konumu [m].
        goal: Hedefin (x, y) konumu [m].
        gates: map_bundle.Gate listesi.

    Returns:
        Gecis; yoksa None.
    """
    for gate in gates:
        start_in_room = is_in_room(start, gate)
        goal_in_room = is_in_room(goal, gate)
        if start_in_room == goal_in_room:
            continue
        enters_room = goal_in_room
        from_a = (gate.room_side == 'b') == enters_room
        first, second = (gate.end_a, gate.end_b) if from_a else (gate.end_b, gate.end_a)
        return GateCrossing(
            gate_id=gate.gate_id, name=gate.name, entry=_facing_pose(first, second),
            exit_pose=(second[0], second[1], _facing_pose(first, second)[2]),
            is_entering=enters_room)
    return None


@dataclass
class GateExit:
    """Gecit icinden kontrollu cikis plani.

    Attributes:
        gate_id: Gecit kimligi.
        end_name: Cikilacak uc, a ya da b.
        from_point: Robotun gecit eksenine iz dusumu (x, y).
        to_point: Cikilacak ucun (x, y) konumu.
        is_reverse: True ise robot cikisa ters bakiyor ve eksen boyunca geri gider.
    """

    gate_id: str
    end_name: str
    from_point: Tuple[float, float]
    to_point: Tuple[float, float]
    is_reverse: bool


def gate_containing(point: Tuple[float, float], gates: Sequence):
    """Noktayi iceren gecit bolgesini dondurur.

    Args:
        point: (x, y) [m].
        gates: map_bundle.Gate listesi.

    Returns:
        Iceren gecit; yoksa None.
    """
    for gate in gates:
        if len(gate.polygon) >= 3 and is_point_in_polygon(point[0], point[1], gate.polygon):
            return gate
    return None


def _angle_difference(first: float, second: float) -> float:
    """Iki yon arasindaki en kucuk farkin mutlak degerini verir.

    Args:
        first: Yon [rad].
        second: Yon [rad].

    Returns:
        Fark [rad], 0 ile pi arasi.
    """
    return abs(math.atan2(math.sin(first - second), math.cos(first - second)))


def plan_exit(robot: Pose, gate, max_heading_error_rad: float = 0.6,
              reverse_penalty_m: float = 0.5) -> Optional[GateExit]:
    """Gecit icindeki robot icin cikis ucunu ve yonunu secer (pivot yok).

    Iki uc de aday: robot uca bakiyorsa ileri, ucun tersine bakiyorsa geri gidilir (arkasi lidara
    kor oldugu icin geri gidis reverse_penalty_m kadar cezalidir). En dusuk maliyet (uca uzaklik +
    ceza) secilir; boylece robot yakin uca, mumkunse ileri cikar.

    Args:
        robot: Robotun (x, y, yaw) pozu, map cercevesinde.
        gate: map_bundle.Gate (end_a, end_b).
        max_heading_error_rad: Eksen yonune izin verilen en buyuk sapma [rad].
        reverse_penalty_m: Geri gidisin maliyet cezasi [m].

    Returns:
        Cikis plani; robot eksenle hizali degilse None.
    """
    ax, ay = gate.end_a[0], gate.end_a[1]
    bx, by = gate.end_b[0], gate.end_b[1]
    length = math.hypot(bx - ax, by - ay)
    ux, uy = (bx - ax) / length, (by - ay) / length
    along = (robot[0] - ax) * ux + (robot[1] - ay) * uy
    foot = (ax + along * ux, ay + along * uy)
    best = None
    for name, direction, target in (('b', (ux, uy), (bx, by)), ('a', (-ux, -uy), (ax, ay))):
        yaw = math.atan2(direction[1], direction[0])
        distance = math.hypot(target[0] - foot[0], target[1] - foot[1])
        for is_reverse, error in ((False, _angle_difference(robot[2], yaw)),
                                  (True, _angle_difference(robot[2], yaw + math.pi))):
            if error > max_heading_error_rad:
                continue
            cost = distance + (reverse_penalty_m if is_reverse else 0.0)
            if best is None or cost < best[0]:
                best = (cost, GateExit(gate.gate_id, name, foot, target, is_reverse))
    return best[1] if best else None
