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

"""Asansor kabininde son yaklasmanin saf hesabi (ROS'suz): onde kalan mesafe.

Kabine girerken robot lidarla ortalanarak ilerler; mesafe lidar taramasindan olculur ve
belirlenen mesafe kalinca durdurulur.
"""

import math
from typing import Optional, Sequence


def front_clearance_m(ranges: Sequence[float], angle_min_rad: float, angle_increment_rad: float,
                      half_angle_rad: float, range_min_m: float, range_max_m: float,
                      nearest_rank: int, lidar_to_front_edge_m: float) -> Optional[float]:
    """Onde, govdenin on kenarindan olculen en yakin engel mesafesini verir.

    Lidar x ekseni robotun onune bakar (yaw 0, kullanici 2026-11-10). Tek aykiri nokta olcumu
    bozmasin diye en yakin nokta degil, en yakin nearest_rank. nokta alinir; gecerli nokta
    sayisi nearest_rank'tan azsa olcum yok sayilir.

    Args:
        ranges: Tarama mesafeleri [m].
        angle_min_rad: Ilk isinin acisi [rad].
        angle_increment_rad: Isinlar arasi aci [rad].
        half_angle_rad: Onden iki yana bakilan dilimin yarim acisi [rad].
        range_min_m: Gecerli en kucuk mesafe [m].
        range_max_m: Gecerli en buyuk mesafe [m].
        nearest_rank: Mesafe olarak alinacak sira (1 = en yakin nokta).
        lidar_to_front_edge_m: Lidardan govdenin on kenarina uzaklik [m].

    Returns:
        On kenardan engele mesafe [m]; dilimde yeterli gecerli nokta yoksa None.
    """
    valid = []
    for index, distance_m in enumerate(ranges):
        angle_rad = angle_min_rad + index * angle_increment_rad
        if abs(angle_rad) > half_angle_rad:
            continue
        if math.isfinite(distance_m) and range_min_m <= distance_m <= range_max_m:
            valid.append(distance_m)
    if len(valid) < nearest_rank:
        return None
    valid.sort()
    return valid[nearest_rank - 1] - lidar_to_front_edge_m
