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

"""Kayitli pozun haritaya uyumu: lidar noktalarinin ne kadari haritadaki engellere oturuyor (ROS'suz).

AMCL robot dururken guncellenmez (update_min_d, update_min_a); geri yuklenen pozun kovaryansi
robot hareket edene kadar verilen degerde kalir ve dogrulugu gostermez. Bu yuzden poz AMCL'ye
verilmeden once tarama o pozda haritaya yerlestirilir: noktalarin tolerance_m icinde dolu
hucreye dusen orani olculur. Oran dusukse poz yanlistir (robot itilmis ya da kat farkli).
"""

from dataclasses import dataclass
import math

import numpy as np

OCCUPIED_THRESHOLD = 65   # nav2 map_server occupied_thresh 0.65 -> 65


@dataclass
class LidarMount:
    """Lidarin base_link'e gore duzlem konumu (description/config/robot.yaml).

    Attributes:
        x_m: Ileri [m].
        y_m: Sola [m].
        yaw_rad: Yon [rad].
        upside_down: Ters monte (roll = pi): tarama acisi isaret degistirir.
    """

    x_m: float
    y_m: float
    yaw_rad: float
    upside_down: bool


class OccupancyMatcher:
    """Haritanin dolu hucrelerini toleransla genisletip tutar; poz basina uyum orani verir."""

    def __init__(self, data, width: int, height: int, resolution_m: float,
                 origin_x_m: float, origin_y_m: float, tolerance_m: float) -> None:
        """Genisletilmis doluluk maskesini kurar.

        Args:
            data: OccupancyGrid.data (satir satir, -1 bilinmeyen, 0..100).
            width: Hucre sayisi (x).
            height: Hucre sayisi (y).
            resolution_m: Hucre boyu [m].
            origin_x_m: Harita kokeni x [m] (koken yonu 0 kabul edilir).
            origin_y_m: Harita kokeni y [m].
            tolerance_m: Noktanin dolu hucreye en fazla uzakligi [m].
        """
        grid = np.asarray(data, dtype=np.int16).reshape(height, width)
        occupied = grid >= OCCUPIED_THRESHOLD
        radius = max(0, int(math.ceil(tolerance_m / resolution_m)))
        dilated = occupied.copy()
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy > radius * radius:
                    continue
                shifted = np.zeros_like(occupied)
                shifted[max(dy, 0):height + min(dy, 0), max(dx, 0):width + min(dx, 0)] = \
                    occupied[max(-dy, 0):height + min(-dy, 0), max(-dx, 0):width + min(-dx, 0)]
                dilated |= shifted
        self.near_occupied = dilated
        self.resolution_m = resolution_m
        self.origin = (origin_x_m, origin_y_m)

    def match_ratio(self, points_base: np.ndarray, x_m: float, y_m: float,
                    yaw_rad: float) -> float:
        """Noktalarin poz altinda dolu hucre yakinina dusen oranini dondurur.

        Args:
            points_base: (N, 2) noktalar base_link cercevesinde [m].
            x_m: Poz x [m] (map).
            y_m: Poz y [m] (map).
            yaw_rad: Poz yonu [rad] (map).

        Returns:
            0..1; nokta yoksa 0. Harita disina dusen nokta uymuyor sayilir.
        """
        if len(points_base) == 0:
            return 0.0
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        world_x = x_m + c * points_base[:, 0] - s * points_base[:, 1]
        world_y = y_m + s * points_base[:, 0] + c * points_base[:, 1]
        col = np.floor((world_x - self.origin[0]) / self.resolution_m).astype(int)
        row = np.floor((world_y - self.origin[1]) / self.resolution_m).astype(int)
        height, width = self.near_occupied.shape
        inside = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        hits = np.zeros(len(points_base), dtype=bool)
        hits[inside] = self.near_occupied[row[inside], col[inside]]
        return float(np.count_nonzero(hits)) / len(points_base)


def scan_points_in_base(ranges, angle_min: float, angle_increment: float, range_min: float,
                        range_max: float, mount: LidarMount) -> np.ndarray:
    """LaserScan mesafelerini base_link duzleminde noktalara cevirir; gecersizler atilir.

    Args:
        ranges: Mesafeler [m].
        angle_min: Ilk isinin acisi [rad] (lidar cercevesi).
        angle_increment: Isinlar arasi aci [rad].
        range_min: Gecerli en kisa mesafe [m].
        range_max: Gecerli en uzun mesafe [m].
        mount: Lidar montaji.

    Returns:
        (N, 2) noktalar [m].
    """
    distances = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(len(distances))
    valid = np.isfinite(distances) & (distances >= range_min) & (distances <= range_max)
    distances, angles = distances[valid], angles[valid]
    if mount.upside_down:
        angles = -angles
    angles = angles + mount.yaw_rad
    return np.column_stack((mount.x_m + distances * np.cos(angles),
                            mount.y_m + distances * np.sin(angles)))
