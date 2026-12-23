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

"""Kabin cikisinin lidar geometrisi (ROS'suz): kapi acikligi ve yan duvar ortalama.

Kabin haritada bilinmeyen bolge oldugundan AMCL yonu guvenilmez; cikis yonu ve ortalama yalniz
lidardan alinir. Lidar x ekseni robotun onune bakar (yaw 0), base_link'te lidar_x_m onde durur.
"""

import math
from typing import List, Optional, Sequence, Tuple

Sector = Tuple[float, float]


def open_sectors(ranges: Sequence[float], angle_min_rad: float, angle_increment_rad: float,
                 open_range_m: float, max_bearing_rad: float,
                 min_width_rad: float) -> List[Sector]:
    """Lidarda uzaga bakan (kapi acikligi) sektorleri bulur.

    Uzak ya da donussuz (inf) isin acik sayilir; gecersiz (nan) isin acik sayilmaz.

    Args:
        ranges: Tarama mesafeleri [m].
        angle_min_rad: Ilk isinin acisi [rad].
        angle_increment_rad: Isinlar arasi aci [rad].
        open_range_m: Bu mesafeden uzak isin aciktir [m].
        max_bearing_rad: Yalniz bu aciya kadar bakilir (robotun onu) [rad].
        min_width_rad: Bundan dar sektor kapi sayilmaz [rad].

    Returns:
        (orta aci, genislik) [rad] listesi; soldan saga degil, tarama sirasiyla.
    """
    sectors: List[Sector] = []
    start: Optional[int] = None
    count = len(ranges)
    for index in range(count + 1):
        is_open = False
        if index < count:
            bearing = angle_min_rad + index * angle_increment_rad
            distance_m = ranges[index]
            is_open = (abs(bearing) <= max_bearing_rad and not math.isnan(distance_m)
                       and distance_m >= open_range_m)
        if is_open and start is None:
            start = index
        elif not is_open and start is not None:
            first = angle_min_rad + start * angle_increment_rad
            last = angle_min_rad + (index - 1) * angle_increment_rad
            width = last - first + angle_increment_rad
            if width >= min_width_rad:
                sectors.append(((first + last) / 2.0, width))
            start = None
    return sectors


def pick_sector(sectors: Sequence[Sector], hint_rad: float = 0.0) -> Optional[Sector]:
    """Ipucuna en yakin sektoru secer (iki kapili kabinde dogru kapiyi ayirmak icin).

    Args:
        sectors: open_sectors ciktisi.
        hint_rad: Beklenen kapi yonu (robota gore) [rad]; tek sektor varsa onemsizdir.

    Returns:
        Secilen (orta aci, genislik); sektor yoksa None.
    """
    if not sectors:
        return None
    return min(sectors, key=lambda sector: abs(sector[0] - hint_rad))


def side_distances(ranges: Sequence[float], angle_min_rad: float, angle_increment_rad: float,
                   range_min_m: float, range_max_m: float, lidar_x_m: float, back_m: float,
                   front_m: float, side_max_m: float, rank: int
                   ) -> Tuple[Optional[float], Optional[float]]:
    """Robotun iki yanindaki duvar mesafelerini verir (govde ekseninden, yan pencerede).

    Args:
        ranges: Tarama mesafeleri [m].
        angle_min_rad: Ilk isinin acisi [rad].
        angle_increment_rad: Isinlar arasi aci [rad].
        range_min_m: Gecerli en kucuk mesafe [m].
        range_max_m: Gecerli en buyuk mesafe [m].
        lidar_x_m: Lidarin base_link'e gore ileri konumu [m].
        back_m: Pencere: base_link'in arkasi [m].
        front_m: Pencere: base_link'in onu [m].
        side_max_m: Bundan uzak yan noktalar yok sayilir [m].
        rank: Mesafe olarak alinacak sira (1 = en yakin nokta); az nokta varsa taraf yok.

    Returns:
        (sol, sag) mesafe [m]; tarafta yeterli nokta yoksa None.
    """
    left: List[float] = []
    right: List[float] = []
    for index, distance_m in enumerate(ranges):
        if not math.isfinite(distance_m) or not range_min_m <= distance_m <= range_max_m:
            continue
        bearing = angle_min_rad + index * angle_increment_rad
        x_m = lidar_x_m + distance_m * math.cos(bearing)
        y_m = distance_m * math.sin(bearing)
        if -back_m <= x_m <= front_m and abs(y_m) <= side_max_m:
            (left if y_m > 0.0 else right).append(abs(y_m))

    def pick(values: List[float]) -> Optional[float]:
        if len(values) < rank:
            return None
        values.sort()
        return values[rank - 1]

    return pick(left), pick(right)


def is_narrow(points: Sequence[Tuple[float, float]], back_m: float, front_m: float,
              inner_half_m: float, outer_half_m: float, rank: int) -> bool:
    """Soyler: govdenin yaninda ya da hemen onunde kenara yakin yuzey var mi (dar gecit).

    Args:
        points: base_link'te (x, y) lidar noktalari [m].
        back_m: Pencere: base_link'in arkasi [m].
        front_m: Pencere: base_link'in onu [m].
        inner_half_m: Bundan icteki noktalar onun isidir (carpma korumasi), sayilmaz [m].
        outer_half_m: Bundan yakin yan yuzey dar gecit sayilir [m].
        rank: Bir yanda en az bu kadar nokta gerekir (tek aykiri nokta saymaz).

    Returns:
        Iki yandan birinde yeterli nokta varsa True.
    """
    left = right = 0
    for x_m, y_m in points:
        if -back_m <= x_m <= front_m and inner_half_m <= abs(y_m) < outer_half_m:
            if y_m > 0.0:
                left += 1
            else:
                right += 1
    return left >= rank or right >= rank


def wall_heading_rad(points: Sequence[Tuple[float, float]], back_m: float, front_m: float,
                     side_max_m: float, min_points: int, min_span_m: float) -> Optional[float]:
    """Kabin yan duvarlarinin robot eksenine gore yonunu verir (kapiya yaklasma acisi).

    Her yanin noktalarina y = a x + b dogrusu uydurulur; duvarlar robot eksenine paralelse 0.
    Iki yan da varsa egimlerin ortalamasi alinir.

    Args:
        points: base_link'te (x, y) lidar noktalari [m].
        back_m: Pencere: base_link'in arkasi [m].
        front_m: Pencere: base_link'in onu [m].
        side_max_m: Bundan uzak yan noktalar yok sayilir [m].
        min_points: Bir yanin dogrusu icin en az nokta sayisi.
        min_span_m: Bir yanin noktalari x yonunde en az bu kadar yayilmali [m].

    Returns:
        Duvar yonu [rad], robotun soluna donmesi gereken aci; yeterli duvar yoksa None.
    """
    slopes: List[float] = []
    for is_left in (True, False):
        side = [(x_m, y_m) for x_m, y_m in points
                if -back_m <= x_m <= front_m and abs(y_m) <= side_max_m
                and (y_m > 0.0) == is_left]
        if len(side) < min_points:
            continue
        mean_x = sum(x_m for x_m, _ in side) / len(side)
        mean_y = sum(y_m for _, y_m in side) / len(side)
        spread = sum((x_m - mean_x) ** 2 for x_m, _ in side)
        if max(x_m for x_m, _ in side) - min(x_m for x_m, _ in side) < min_span_m or spread <= 0.0:
            continue
        slopes.append(sum((x_m - mean_x) * (y_m - mean_y) for x_m, y_m in side) / spread)
    if not slopes:
        return None
    return math.atan(sum(slopes) / len(slopes))


def steer_rad_s(left_m: Optional[float], right_m: Optional[float], bearing_rad: float,
                k_bearing: float, k_lateral: float, max_rad_s: float,
                shift_rate_m_s: float = 0.0, kd_lateral: float = 0.0) -> float:
    """Kapi acikligina ve yan duvarlara gore donme hizini verir (yanal PD).

    Args:
        left_m: Sol duvar mesafesi [m]; yoksa None.
        right_m: Sag duvar mesafesi [m]; yoksa None.
        bearing_rad: Kapi acikliginin orta acisi (robota gore, sola pozitif) [rad].
        k_bearing: Aciklik yonu kazanci [1/s].
        k_lateral: Yanal ortalama oransal kazanci [rad/s per m].
        max_rad_s: Azami donme hizi [rad/s].
        shift_rate_m_s: Yanal hatanin degisim hizi [m/s] (sola pozitif).
        kd_lateral: Yanal turev kazanci [rad/s per m/s]; yon salinimini sondurur.

    Returns:
        Donme hizi [rad/s]; sola pozitif.
    """
    omega = k_bearing * bearing_rad
    if left_m is not None and right_m is not None:
        # Sol duvar yakinsa (left < right) saga, yani negatif donulur.
        omega += k_lateral * (left_m - right_m) / 2.0 + kd_lateral * shift_rate_m_s
    return max(-max_rad_s, min(max_rad_s, omega))


def guard_speed_mps(clearance_m: Optional[float], stop_m: float, gain: float,
                    min_mps: float, max_mps: float) -> float:
    """Govde onundeki bosluga gore ilerleme hizi tavanini verir (carpma korumasi).

    Bosluk stop_m'ye inince 0; ustunde bosluga orantili, en az min_mps (yavasca yanasir,
    asimptotik olarak durmaz), en cok max_mps.

    Args:
        clearance_m: Govde seridinde on kenardan ilk engele mesafe [m]; None engel yok.
        stop_m: Durulacak bosluk [m].
        gain: Oransal kazanc [1/s].
        min_mps: Durmadan onceki en dusuk hiz [m/s].
        max_mps: Tavan [m/s].

    Returns:
        Hiz tavani [m/s].
    """
    if clearance_m is None:
        return max_mps
    if clearance_m <= stop_m:
        return 0.0
    return min(max_mps, max(min_mps, gain * (clearance_m - stop_m)))
