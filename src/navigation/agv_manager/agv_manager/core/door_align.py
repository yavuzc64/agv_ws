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

"""Kapi ortalama, govde seridi olcumu ve ondeki engelin duvar mi oldugu (ROS'suz).

Noktalar base_link'tedir: x ileri, y sola pozitif.
"""

import math
from typing import List, NamedTuple, Optional, Sequence, Tuple

import numpy as np

Point = Tuple[float, float]


class Gap(NamedTuple):
    """Ondeki en dar gecit (kapi kasasi)."""

    shift_m: float
    width_m: float
    ahead_m: float


class Wall(NamedTuple):
    """Govde seridinde ondeki en yakin yuzeyin dogru uydurmasi."""

    ahead_m: float      # on kenardan uzaklik [m]
    length_m: float     # dogru boyunca uzunluk [m]
    angle_rad: float    # yuzeyin robot ekseninin dikine gore acisi [rad]
    rms_m: float        # dogrudan sapma (en kotu %10 atilarak) [m]


def scan_points(ranges: Sequence[float], angle_min_rad: float, angle_increment_rad: float,
                range_min_m: float, range_max_m: float, lidar_x_m: float) -> List[Point]:
    """Taramayi base_link noktalarina cevirir (lidar yaw 0).

    Args:
        ranges: Tarama mesafeleri [m].
        angle_min_rad: Ilk isinin acisi [rad].
        angle_increment_rad: Isinlar arasi aci [rad].
        range_min_m: Gecerli en kucuk mesafe [m].
        range_max_m: Gecerli en buyuk mesafe [m].
        lidar_x_m: Lidarin base_link'e gore ileri konumu [m].

    Returns:
        (x, y) noktalari [m].
    """
    points = []
    for index, distance_m in enumerate(ranges):
        if not math.isfinite(distance_m) or not range_min_m <= distance_m <= range_max_m:
            continue
        angle = angle_min_rad + index * angle_increment_rad
        points.append((lidar_x_m + distance_m * math.cos(angle), distance_m * math.sin(angle)))
    return points


def narrowest_gap(points: Sequence[Point], near_m: float, far_m: float, side_max_m: float,
                  bin_m: float = 0.2, rank: int = 3) -> Optional[Gap]:
    """Ondeki pencerede iki yani da dolu en dar dilimi bulur.

    Args:
        points: base_link noktalari.
        near_m: Pencerenin yakin siniri (x) [m].
        far_m: Pencerenin uzak siniri (x) [m].
        side_max_m: Bundan uzak yan noktalar yok sayilir [m].
        bin_m: Dilim boyu [m].
        rank: Taraf mesafesi: en yakin bu siradaki nokta.

    Returns:
        Kayma (sola pozitif, robotun gitmesi gereken yon), genislik ve uzaklik; yoksa None.
    """
    best: Optional[Gap] = None
    for index in range(int(round((far_m - near_m) / bin_m))):
        low = near_m + index * bin_m
        left = sorted(y for x, y in points if low <= x < low + bin_m and 0.0 < y <= side_max_m)
        right = sorted(-y for x, y in points
                       if low <= x < low + bin_m and -side_max_m <= y < 0.0)
        if len(left) < rank or len(right) < rank:
            continue
        gap = Gap((left[rank - 1] - right[rank - 1]) / 2.0, left[rank - 1] + right[rank - 1],
                  low + bin_m / 2.0)
        if best is None or gap.width_m < best.width_m:
            best = gap
    return best


def corridor_clearance_m(points: Sequence[Point], half_width_m: float, front_edge_m: float,
                         rank: int = 3) -> Optional[float]:
    """Govde genisligindeki seritte on kenardan ilk engele mesafeyi verir.

    Args:
        points: base_link noktalari.
        half_width_m: Seridin yarim eni [m].
        front_edge_m: Govde on kenarinin base_link'e uzakligi [m].
        rank: Mesafe olarak alinacak sira (1 = en yakin nokta).

    Returns:
        Mesafe [m]; seritte yeterli nokta yoksa None.
    """
    ahead = sorted(x for x, y in points if x > front_edge_m and abs(y) <= half_width_m)
    if len(ahead) < rank:
        return None
    return ahead[rank - 1] - front_edge_m


def contact_y(points: Sequence[Point], half_width_m: float, x_from_m: float, x_to_m: float,
              rank: int = 3) -> Optional[float]:
    """Govde eninde, verilen boyuna aralikta degen ya da degmek uzere olan seyin yerini verir.

    Args:
        points: base_link noktalari.
        half_width_m: Bundan yakin yanal mesafe temas sayilir [m].
        x_from_m: Aralik basi (base_link) [m].
        x_to_m: Aralik sonu [m].
        rank: Gereken en az nokta (tek aykiri nokta saymaz).

    Returns:
        Noktalarin ortalama y'si (sol pozitif) [m]; temas yoksa None.
    """
    near = [y for x, y in points if x_from_m <= x <= x_to_m and abs(y) <= half_width_m]
    if len(near) < rank:
        return None
    return sum(near) / len(near)


def front_wall(points: Sequence[Point], half_width_m: float, front_edge_m: float,
               depth_band_m: float, rank: int = 3, min_points: int = 10) -> Optional[Wall]:
    """Govde seridindeki en yakin yuzeye dogru uydurur.

    Seritte on kenardan ileri noktalarin en yakinindan depth_band_m derinlige kadar olanlar
    alinir (egik duvar da sigar; duvarin onunde duran insan sapmayi buyutur).

    Args:
        points: base_link noktalari.
        half_width_m: Seridin yarim eni [m].
        front_edge_m: Govde on kenarinin base_link'e uzakligi [m].
        depth_band_m: En yakin noktadan geriye alinan derinlik [m].
        rank: En yakin mesafe olarak alinacak sira.
        min_points: Bundan az noktayla uydurma yapilmaz.

    Returns:
        Uydurma; yeterli nokta yoksa None.
    """
    ahead = np.array([(x, y) for x, y in points if x > front_edge_m and abs(y) <= half_width_m])
    if len(ahead) < max(min_points, rank):
        return None
    nearest_m = float(np.sort(ahead[:, 0])[rank - 1])
    ahead = ahead[ahead[:, 0] <= nearest_m + depth_band_m]
    if len(ahead) < min_points:
        return None
    centered = ahead - ahead.mean(axis=0)
    _, vectors = np.linalg.eigh(centered.T @ centered / len(centered))
    direction, normal = vectors[:, 1], vectors[:, 0]
    residuals = np.sort(np.abs(centered @ normal))[:max(1, int(0.9 * len(centered)))]
    along = centered @ direction
    return Wall(nearest_m - front_edge_m, float(along.max() - along.min()),
                math.atan2(abs(direction[0]), abs(direction[1])),
                float(np.sqrt(np.mean(residuals ** 2))))


def is_wall(wall: Optional[Wall], min_length_m: float, max_rms_m: float,
            max_angle_rad: float) -> bool:
    """Uydurmanin duz ve robota dik bir duvar (kabin dip duvari) olup olmadigini soyler.

    Args:
        wall: front_wall sonucu.
        min_length_m: Duz kismin en kisa uzunlugu [m].
        max_rms_m: Dogrudan en buyuk sapma [m].
        max_angle_rad: Dikten en buyuk aci [rad].

    Returns:
        Duvarsa True; insan, esya ya da olculemeyen durum False.
    """
    return (wall is not None and wall.length_m >= min_length_m and wall.rms_m <= max_rms_m
            and wall.angle_rad <= max_angle_rad)
