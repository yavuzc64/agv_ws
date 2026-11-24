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
