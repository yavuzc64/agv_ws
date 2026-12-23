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

"""Asansor secimi (ROS'suz): hedef kata ulasan binis dizilerini bulur ve siralar.

Sira: en az binis (gerekirse aktarma), sonra oncelik (yoldaki en dusuk oncelikli asansor), sonra
duz uzaklik. Sorunlu isaretlenen ya da katalogda kapali asansorler dislanir. Yalniz gorev
basinda ve asansor sorununda cagrilir; kat ve asansor sayisi kucuk oldugu icin tum en kisa
yollar acilir.
"""

from dataclasses import dataclass
import math
from typing import AbstractSet, Dict, List, Optional, Tuple

from agv_manager.core.building import Building
from navigation.core.map_bundle import Elevator

Point = Tuple[float, float]


@dataclass(frozen=True)
class Ride:
    """Tek binis.

    Attributes:
        elevator_id: Asansor.
        from_floor: Binilen kat.
        to_floor: Inilen kat.
        entry_door: Binilen kapi (a, b).
        exit_door: Inilen kapi (a, b).
    """

    elevator_id: str
    from_floor: str
    to_floor: str
    entry_door: str
    exit_door: str


def approach_point(elevator: Elevator, door: str) -> Point:
    """Nav2'nin kapiya yaklasirken gidecegi nokta: oda varsa door_out, yoksa front.

    Args:
        elevator: Kattaki asansor.
        door: Kapi.

    Returns:
        (x, y) [m].
    """
    landing = elevator.landings[door]
    pose = landing.door_out if landing.door_out is not None else landing.front
    return pose[0], pose[1]


def nearest_door(elevator: Elevator, position: Optional[Point]) -> str:
    """Konuma en yakin kapiyi verir; konum yoksa birincil kapiyi.

    Args:
        elevator: Kattaki asansor.
        position: map cercevesinde (x, y) ya da None.

    Returns:
        Kapi.
    """
    if position is None:
        return elevator.primary_door
    return min(sorted(elevator.landings),
               key=lambda door: math.dist(position, approach_point(elevator, door)))


def _floor_sequences(building: Building, start: str, goal: str,
                     usable: AbstractSet[str]) -> List[List[Tuple[str, str]]]:
    """En az binisli tum (asansor, inilen kat) dizilerini genislik oncelikli aramayla bulur.

    Args:
        building: Bina.
        start: Baslangic kati.
        goal: Hedef kat.
        usable: Kullanilabilir asansor kimlikleri.

    Returns:
        Diziler; yol yoksa bos.
    """
    served = {}
    for floor, bundle in building.floors.items():
        for elevator in bundle.elevators:
            if elevator.elevator_id in usable:
                served.setdefault(elevator.elevator_id, []).append(floor)
    frontier = [(start, [])]
    visited = {start}
    while frontier:
        found, following, reached = [], [], set()
        for floor, path in frontier:
            for elevator_id, floors in sorted(served.items()):
                if floor not in floors:
                    continue
                for next_floor in sorted(floors):
                    if next_floor in visited:
                        continue
                    extended = path + [(elevator_id, next_floor)]
                    if next_floor == goal:
                        found.append(extended)
                    else:
                        following.append((next_floor, extended))
                        reached.add(next_floor)
        if found:
            return found
        visited |= reached
        frontier = following
    return []


def _build_route(building: Building, start: str, sequence: List[Tuple[str, str]],
                 start_xy: Optional[Point], goal_xy: Optional[Point]
                 ) -> Tuple[List[Ride], float]:
    """Dizinin kapilarini secer ve yaklasik yuruyus uzakligini hesaplar.

    Args:
        building: Bina.
        start: Baslangic kati.
        sequence: (asansor, inilen kat) dizisi.
        start_xy: Robotun konumu; bilinmiyorsa None.
        goal_xy: Hedefin konumu; bilinmiyorsa None.

    Returns:
        Binisler ve kat ici duz uzakliklarin toplami [m].
    """
    rides, total_m, floor, position = [], 0.0, start, start_xy
    for index, (elevator_id, next_floor) in enumerate(sequence):
        boarding = building.elevator(floor, elevator_id)
        entry = nearest_door(boarding, position)
        if position is not None:
            total_m += math.dist(position, approach_point(boarding, entry))
        arrival = building.elevator(next_floor, elevator_id)
        is_last = index == len(sequence) - 1
        # Aktarmada sonraki asansor bilinmeden kapi secilemez; ayni taraftaki kapi tercih edilir.
        exit_door = nearest_door(arrival, goal_xy if is_last else None)
        rides.append(Ride(elevator_id, floor, next_floor, entry, exit_door))
        floor, position = next_floor, approach_point(arrival, exit_door)
    if goal_xy is not None and position is not None:
        total_m += math.dist(position, goal_xy)
    return rides, total_m


def find_routes(building: Building, start: str, goal: str, start_xy: Optional[Point] = None,
                goal_xy: Optional[Point] = None,
                excluded: AbstractSet[str] = frozenset()) -> List[List[Ride]]:
    """Hedef kata giden yollari tercih sirasiyla verir; ilki kullanilir, digerleri yedektir.

    Args:
        building: Bina.
        start: Bulunulan kat.
        goal: Hedef kat.
        start_xy: Robotun konumu.
        goal_xy: Hedefin konumu.
        excluded: Bu gorevde sorunlu isaretlenen asansorler.

    Returns:
        Yol listesi; ayni kattaysa [[]], ulasilamiyorsa [].
    """
    if start == goal:
        return [[]]
    usable = {item.elevator_id for bundle in building.floors.values()
              for item in bundle.elevators
              if item.elevator_id not in excluded and building.settings(item.elevator_id).enabled}
    ranked = []
    for sequence in _floor_sequences(building, start, goal, usable):
        rides, distance_m = _build_route(building, start, sequence, start_xy, goal_xy)
        priorities = [building.settings(ride.elevator_id).priority for ride in rides]
        ranked.append(((-min(priorities), -sum(priorities), distance_m), rides))
    return [rides for _, rides in sorted(ranked, key=lambda item: item[0])]


def floor_entry_points(building: Building, start: str, start_xy: Optional[Point],
                       goals: Dict[str, Point]) -> Dict[str, Point]:
    """Her hedef kata asansorden inilen yeri verir; yolu olmayan kat sonuca girmez.

    Args:
        building: Bina.
        start: Bulunulan kat.
        start_xy: Robotun konumu.
        goals: Kat -> o kattaki bir hedefin (x, y) konumu; kapi secimi ona gore yapilir.

    Returns:
        Kat -> inilen noktanin (x, y) [m] degeri.
    """
    entries = {}
    for floor, goal_xy in goals.items():
        if floor == start:
            continue
        routes = find_routes(building, start, floor, start_xy, goal_xy)
        if not routes or not routes[0]:
            continue
        last = routes[0][-1]
        arrival = building.elevator(floor, last.elevator_id)
        if arrival is not None:
            entries[floor] = approach_point(arrival, last.exit_door)
    return entries
