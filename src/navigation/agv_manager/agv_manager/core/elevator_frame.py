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

"""Poz donusumu (ROS'suz): kabindeki robotun pozunu bir katin haritasindan digerine tasir.

Iki haritada da asansorun 'cabin' noktasi ayni fiziksel yer ve yondur; robotun kabine gore
konumu kat degisirken degismez.
"""

import math
from typing import Optional, Tuple

from agv_manager.core.building import Building
from agv_manager.core.elevator_route import wrap_angle_rad
from agv_manager.core.elevator_zone import CABIN_RADIUS_M

Pose = Tuple[float, float, float]


def to_other_floor(pose: Pose, from_cabin: Pose, to_cabin: Pose) -> Pose:
    """Kaynak kat pozunu hedef kat pozuna donusturur.

    Args:
        pose: Robotun kaynak haritadaki (x, y, yaw) pozu.
        from_cabin: Kaynak haritadaki kabin noktasi.
        to_cabin: Hedef haritadaki kabin noktasi.

    Returns:
        Hedef haritadaki (x, y, yaw).
    """
    # Once kabin cercevesine (ters donusum), sonra hedef kabin pozuyla haritaya.
    turn_rad = to_cabin[2] - from_cabin[2]
    dx, dy = pose[0] - from_cabin[0], pose[1] - from_cabin[1]
    x_m = to_cabin[0] + math.cos(turn_rad) * dx - math.sin(turn_rad) * dy
    y_m = to_cabin[1] + math.sin(turn_rad) * dx + math.cos(turn_rad) * dy
    return x_m, y_m, wrap_angle_rad(pose[2] + turn_rad)


def plan_arrival(building: Building, floor: str, elevator_id: str, target_floor: str,
                 pose: Optional[Pose]) -> Tuple[str, Pose]:
    """Elle kat gecisini hesaplar: kabindeki robot icin hedef paket ve ilk poz.

    Robot kabinde sayilir: poz yoksa ya da kabin noktasindan uzaksa kabin noktasi kullanilir.

    Args:
        building: Bina.
        floor: Bulunulan kat.
        elevator_id: Binilen asansor.
        target_floor: Varilan kat.
        pose: Robotun bulunulan kat haritasindaki pozu; None ya da kabin noktasindan uzaksa
            kabin noktasi pozu sayilir (kabinde odometri kayar; kata varan robot kabindedir,
            kullanici 2026-12-22).

    Returns:
        (map_id, hedef haritadaki poz).

    Raises:
        ValueError: Kat ya da asansor uygun degilse.
    """
    here = building.elevator(floor, elevator_id)
    if here is None:
        raise ValueError(f"bulunulan katta ({floor}) '{elevator_id}' asansoru yok")
    if target_floor == floor:
        raise ValueError(f'zaten {floor}. kattasiniz')
    there = building.elevator(target_floor, elevator_id)
    if there is None:
        raise ValueError(f"'{elevator_id}' {target_floor}. kata gitmiyor ya da kat yayinlanmamis")
    if pose is None or math.dist(pose[:2], here.cabin[:2]) > CABIN_RADIUS_M:
        pose = here.cabin
    return building.floors[target_floor].map_id, to_other_floor(pose, here.cabin, there.cabin)
