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

"""Kayitli pozun haritaya uyumu: lidar noktalarinin haritadaki engellere oturma orani (ROS'suz).

AMCL robot dururken guncellenmez (update_min_d, update_min_a); geri yuklenen pozun kovaryansi
robot hareket edene kadar verilen degerde kalir ve dogrulugu gostermez. Bu yuzden poz AMCL'ye
verilmeden once tarama o pozda haritaya yerlestirilir: noktalarin tolerance_m icinde dolu
hucreye dusen orani olculur. Oran dusukse poz yanlistir (robot itilmis ya da kat farkli).

Ayni oran surus sirasinda lokalizasyon sagligini olcer; poz kaybolunca search_best_pose tahmin
cevresinde kucuk bir izgara aramasiyla taramayi haritaya en iyi oturtan pozu bulur.
"""

from dataclasses import dataclass
import math

import numpy as np

OCCUPIED_THRESHOLD = 65   # nav2 map_server occupied_thresh 0.65 -> 65
CANDIDATE_COUNT = 6       # tam tur aramasinda ince aramaya giren ayri tepe sayisi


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


def _dilate(mask: np.ndarray, radius: int) -> np.ndarray:
    """Maskeyi hucre cinsinden yaricap kadar (daire) genisletir.

    Args:
        mask: (yukseklik, genislik) bool dizi.
        radius: Yaricap [hucre]; 0 ya da negatif genisletmez.

    Returns:
        Genisletilmis kopya.
    """
    height, width = mask.shape
    dilated = mask.copy()
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dx * dx + dy * dy > radius * radius:
                continue
            shifted = np.zeros_like(mask)
            shifted[max(dy, 0):height + min(dy, 0), max(dx, 0):width + min(dx, 0)] = \
                mask[max(-dy, 0):height + min(-dy, 0), max(-dx, 0):width + min(-dx, 0)]
            dilated |= shifted
    return dilated


class OccupancyMatcher:
    """Haritanin dolu hucrelerini toleransla genisletip tutar; poz basina uyum orani verir."""

    def __init__(self, data, width: int, height: int, resolution_m: float,
                 origin_x_m: float, origin_y_m: float, tolerance_m: float,
                 clearance_m: float = 0.25) -> None:
        """Genisletilmis doluluk maskesini kurar.

        Args:
            data: OccupancyGrid.data (satir satir, -1 bilinmeyen, 0..100).
            width: Hucre sayisi (x).
            height: Hucre sayisi (y).
            resolution_m: Hucre boyu [m].
            origin_x_m: Harita kokeni x [m] (koken yonu 0 kabul edilir).
            origin_y_m: Harita kokeni y [m].
            tolerance_m: Noktanin dolu hucreye en fazla uzakligi [m].
            clearance_m: Robot merkezinin dolu hucreye en az uzakligi; daha yakin ya da bos
                olmayan hucre poz adayi olamaz [m].
        """
        grid = np.asarray(data, dtype=np.int16).reshape(height, width)
        occupied = grid >= OCCUPIED_THRESHOLD
        self.near_occupied = _dilate(occupied, int(math.ceil(tolerance_m / resolution_m)))
        is_free = (grid >= 0) & (grid < OCCUPIED_THRESHOLD)
        self.occupied, self.free = occupied, is_free
        self.standable = is_free & ~_dilate(occupied, int(math.ceil(clearance_m / resolution_m)))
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
        return float(np.count_nonzero(self.hits(world_x, world_y))) / len(points_base)

    def hits(self, world_x: np.ndarray, world_y: np.ndarray) -> np.ndarray:
        """Harita noktalarinin dolu hucre yakinina dusup dusmedigini dondurur.

        Args:
            world_x: Noktalarin x'i [m] (map); herhangi bir sekil.
            world_y: Noktalarin y'si [m] (map); world_x ile ayni sekil.

        Returns:
            Ayni sekilde bool dizi; harita disi False.
        """
        return self._lookup(self.near_occupied, world_x, world_y)

    def can_stand(self, world_x: np.ndarray, world_y: np.ndarray) -> np.ndarray:
        """Robot merkezi bu noktalarda olabilir mi: haritanin bos alani ve duvardan uzak.

        Args:
            world_x: x [m] (map); herhangi bir sekil.
            world_y: y [m] (map); world_x ile ayni sekil.

        Returns:
            Ayni sekilde bool dizi; harita disi False.
        """
        return self._lookup(self.standable, world_x, world_y)

    def can_stand_at(self, x_m: float, y_m: float) -> bool:
        """Tek nokta icin can_stand.

        Args:
            x_m: x [m] (map).
            y_m: y [m] (map).

        Returns:
            Robot merkezi bu noktada olabiliyorsa True.
        """
        return bool(self.can_stand(np.array([x_m]), np.array([y_m]))[0])

    def is_free(self, world_x: np.ndarray, world_y: np.ndarray) -> np.ndarray:
        """Noktalarin haritanin bos hucresinde olup olmadigini dondurur.

        Args:
            world_x: x [m] (map); herhangi bir sekil.
            world_y: y [m] (map); world_x ile ayni sekil.

        Returns:
            Ayni sekilde bool dizi; harita disi ve bilinmeyen False.
        """
        return self._lookup(self.free, world_x, world_y)

    def is_occupied(self, world_x: np.ndarray, world_y: np.ndarray) -> np.ndarray:
        """Noktalarin dolu hucrede olup olmadigini dondurur.

        Args:
            world_x: x [m] (map); herhangi bir sekil.
            world_y: y [m] (map); world_x ile ayni sekil.

        Returns:
            Ayni sekilde bool dizi; harita disi False.
        """
        return self._lookup(self.occupied, world_x, world_y)

    def _lookup(self, mask: np.ndarray, world_x: np.ndarray,
                world_y: np.ndarray) -> np.ndarray:
        """Maskeyi harita noktalarinda okur.

        Args:
            mask: Hucre maskesi.
            world_x: x [m] (map).
            world_y: y [m] (map).

        Returns:
            Maske degerleri; harita disi False.
        """
        col = np.floor((world_x - self.origin[0]) / self.resolution_m).astype(int)
        row = np.floor((world_y - self.origin[1]) / self.resolution_m).astype(int)
        height, width = mask.shape
        inside = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        result = np.zeros(np.shape(world_x), dtype=bool)
        result[inside] = mask[row[inside], col[inside]]
        return result


@dataclass
class SearchWindow:
    """Yerel poz aramasinin penceresi.

    Attributes:
        xy_range_m: Tahminin her iki yanina aranan mesafe [m].
        xy_step_m: Konum adimi [m].
        yaw_range_rad: Tahminin her iki yanina aranan aci [rad].
        yaw_step_rad: Aci adimi [rad].
        max_points: Hiz icin kullanilan en fazla tarama noktasi (esit aralikla seyreltilir).
        tie_tolerance: Bu kadar yakin oranlar esit sayilir; tahmine en yakin poz secilir.
        back_range_m: 0'dan buyukse konum, tahminin yonu boyunca bu kadar geriye (ve
            xy_range_m ileriye), yanlara xy_range_m aranir; patinajdan sonra poz geride kalir.
    """

    xy_range_m: float = 0.5
    xy_step_m: float = 0.05
    yaw_range_rad: float = math.radians(20.0)
    yaw_step_rad: float = math.radians(2.0)
    max_points: int = 360
    tie_tolerance: float = 0.02
    back_range_m: float = 0.0
    forward_range_m: float = 0.0  # geri aramada ileriye de bu kadar bakilir [m]


@dataclass
class PoseMatch:
    """Aramanin buldugu poz.

    Attributes:
        ratio: Uyum orani (0..1).
        x_m: Poz x [m] (map).
        y_m: Poz y [m] (map).
        yaw_rad: Poz yonu [rad] (map).
    """

    ratio: float
    x_m: float
    y_m: float
    yaw_rad: float


def search_best_pose(matcher: OccupancyMatcher, points_base: np.ndarray, x_m: float, y_m: float,
                     yaw_rad: float, window: SearchWindow) -> PoseMatch:
    """Tahmin cevresinde taramayi haritaya en iyi oturtan pozu izgara aramasiyla bulur.

    Koridorda bir eksen boyunca bircok poz ayni orani verir; bu durumda tahmine en yakin olan
    secilir ki robot koridor boyunca rastgele bir yere atlamasin.

    Args:
        matcher: Harita eslestiricisi.
        points_base: (N, 2) tarama noktalari base_link cercevesinde [m].
        x_m: Tahmin x [m] (map).
        y_m: Tahmin y [m] (map).
        yaw_rad: Tahmin yonu [rad] (map).
        window: Arama penceresi.

    Returns:
        En iyi poz; nokta yoksa tahmin ve oran 0.
    """
    if len(points_base) == 0:
        return PoseMatch(0.0, x_m, y_m, yaw_rad)
    stride = max(1, int(math.ceil(len(points_base) / window.max_points)))
    points = points_base[::stride]
    xy_count = int(round(window.xy_range_m / window.xy_step_m))
    yaw_count = int(round(window.yaw_range_rad / window.yaw_step_rad))
    xy_offsets = np.arange(-xy_count, xy_count + 1) * window.xy_step_m
    if window.back_range_m > 0.0:
        back_count = int(round(window.back_range_m / window.xy_step_m))
        ahead_count = max(xy_count, int(round(window.forward_range_m / window.xy_step_m)))
        along = np.arange(-back_count, ahead_count + 1) * window.xy_step_m
        along_grid, side_grid = (grid.ravel() for grid in np.meshgrid(along, xy_offsets))
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        offset_x = c * along_grid - s * side_grid
        offset_y = s * along_grid + c * side_grid
    else:
        offset_x, offset_y = (grid.ravel() for grid in np.meshgrid(xy_offsets, xy_offsets))
    yaw_offsets = np.arange(-yaw_count, yaw_count + 1) * window.yaw_step_rad
    ratios = np.empty((len(yaw_offsets), len(offset_x)))
    for index, yaw_offset in enumerate(yaw_offsets):
        c, s = math.cos(yaw_rad + yaw_offset), math.sin(yaw_rad + yaw_offset)
        rotated_x = c * points[:, 0] - s * points[:, 1]
        rotated_y = s * points[:, 0] + c * points[:, 1]
        world_x = x_m + offset_x[:, None] + rotated_x[None, :]
        world_y = y_m + offset_y[:, None] + rotated_y[None, :]
        ratios[index] = matcher.hits(world_x, world_y).mean(axis=1)
    # Esit sayilan adaylar arasindan tahmine en yakin olani: aci farki, yaricapi 1 m kabul
    # edilerek mesafeye cevrilir.
    displacement = (offset_x[None, :] ** 2 + offset_y[None, :] ** 2
                    + yaw_offsets[:, None] ** 2)
    # Harita disina, bilinmeyen alana ya da duvarin icine poz verilmez.
    allowed = matcher.can_stand(x_m + offset_x, y_m + offset_y)
    if not allowed.any():
        return PoseMatch(0.0, x_m, y_m, yaw_rad)
    ratios = np.where(allowed[None, :], ratios, -1.0)
    candidates = (ratios >= ratios.max() - window.tie_tolerance) & allowed[None, :]
    yaw_index, xy_index = np.unravel_index(
        np.argmin(np.where(candidates, displacement, np.inf)), ratios.shape)
    return PoseMatch(float(ratios[yaw_index, xy_index]), x_m + float(offset_x[xy_index]),
                     y_m + float(offset_y[xy_index]), yaw_rad + float(yaw_offsets[yaw_index]))


def _full_turn_candidates(matcher: OccupancyMatcher, points_base: np.ndarray, center: tuple,
                          xy_range_m: float) -> list:
    """Bir yerin cevresinde tam turda birbirinden ayri en iyi pozlari bulur.

    Once 10 cm ve 4 derece adimla taranir, sonra her tepe ince aramayla iyilestirilir; tek ince
    arama yonetici dongusunu saniyelerce durdururdu. Tek tepe alinmaz: oda bazi acilardan
    kendine benzer ve kaba adimda yanlis tepe one gecebilir (kayit 2026-12-22 14:08).

    Args:
        matcher: Harita eslestiricisi.
        points_base: (N, 2) tarama noktalari base_link cercevesinde [m].
        center: Beklenen (x [m], y [m], yaw [rad]) poz (map).
        xy_range_m: Her yana aranan mesafe [m].

    Returns:
        PoseMatch listesi (en fazla CANDIDATE_COUNT).
    """
    x_m, y_m, yaw_rad = center
    points = points_base[::max(1, int(math.ceil(len(points_base) / 180)))]
    count = int(round(xy_range_m / 0.10))
    steps = np.arange(-count, count + 1) * 0.10
    offset_x, offset_y = (grid.ravel() for grid in np.meshgrid(steps, steps))
    yaw_offsets = np.radians(np.arange(-180.0, 180.0, 4.0))
    allowed = matcher.can_stand(x_m + offset_x, y_m + offset_y)
    ratios = np.empty((len(yaw_offsets), len(offset_x)))
    for index, yaw_offset in enumerate(yaw_offsets):
        c, s = math.cos(yaw_rad + yaw_offset), math.sin(yaw_rad + yaw_offset)
        world_x = x_m + offset_x[:, None] + (c * points[:, 0] - s * points[:, 1])[None, :]
        world_y = y_m + offset_y[:, None] + (s * points[:, 0] + c * points[:, 1])[None, :]
        ratios[index] = np.where(allowed, matcher.hits(world_x, world_y).mean(axis=1), 0.0)
    fine = SearchWindow(xy_range_m=0.15, yaw_range_rad=math.radians(6.0))
    candidates = []
    while len(candidates) < CANDIDATE_COUNT and ratios.max() > 0.0:
        row, col = np.unravel_index(ratios.argmax(), ratios.shape)
        candidates.append(search_best_pose(
            matcher, points_base, x_m + float(offset_x[col]), y_m + float(offset_y[col]),
            yaw_rad + float(yaw_offsets[row]), fine))
        # Ayni tepenin komsulari ikinci aday sayilmasin.
        turn = np.abs((yaw_offsets - yaw_offsets[row] + math.pi) % (2.0 * math.pi) - math.pi)
        is_near = np.hypot(offset_x - offset_x[col], offset_y - offset_y[col]) < 0.45
        ratios[np.ix_(turn < math.radians(22.0), is_near)] = 0.0
    return candidates


def search_around_centers(matcher: OccupancyMatcher, points_base: np.ndarray, centers: list,
                          xy_range_m: float, tie_tolerance: float = 0.05) -> PoseMatch:
    """Beklenen yerlerin cevresinde tam turda poz arar.

    Args:
        matcher: Harita eslestiricisi.
        points_base: (N, 2) tarama noktalari base_link cercevesinde [m].
        centers: Beklenen (x [m], y [m], yaw [rad]) pozlar, en olasi once; bos olamaz.
        xy_range_m: Her yana aranan mesafe [m].
        tie_tolerance: En iyiye bu kadar yakin adaylar esit sayilir, ilk beklenen poza en yakin
            olani secilir.

    Returns:
        En iyi poz; nokta ya da durulabilir yer yoksa ilk beklenen poz ve oran 0.
    """
    x_m, y_m, yaw_rad = centers[0]
    candidates = [match for center in centers if len(points_base) > 0
                  for match in _full_turn_candidates(matcher, points_base, center, xy_range_m)]
    if not candidates:
        return PoseMatch(0.0, x_m, y_m, yaw_rad)
    limit = max(match.ratio for match in candidates) - tie_tolerance
    return min((match for match in candidates if match.ratio >= limit), key=lambda match: (
        (match.x_m - x_m) ** 2 + (match.y_m - y_m) ** 2
        + math.remainder(match.yaw_rad - yaw_rad, 2.0 * math.pi) ** 2))


def required_match(distance_m: float, min_match: float, jump_m: float,
                   jump_min_match: float) -> float:
    """Bulunan pozun kabulu icin gereken uyum: uzaga atlama daha guclu kanit ister.

    Args:
        distance_m: Tahmine uzaklik [m].
        min_match: Yakin duzeltme icin en az uyum.
        jump_m: Bundan uzak duzeltme sicrama sayilir [m].
        jump_min_match: Sicrama icin en az uyum.

    Returns:
        En az uyum orani.
    """
    return jump_min_match if distance_m > jump_m else min_match


@dataclass(frozen=True)
class SearchRules:
    """Bulunan pozun kabul kosullari.

    Attributes:
        min_match: Konum dogru sayilan uyum.
        jump_m: Bundan uzak duzeltme sicrama sayilir [m].
        jump_min_match: Sicrama icin en az uyum.
        min_gain: Mevcut pozun uyumuna gore en az kazanc.
    """

    min_match: float
    jump_m: float
    jump_min_match: float
    min_gain: float


def find_better_pose(matcher: OccupancyMatcher, points_base: np.ndarray, estimate: tuple,
                     ratio: float, windows: list, rules: SearchRules) -> tuple:
    """Pencereleri sirayla arar; kurallari saglayan ilk poz kabul edilir.

    Tahmin duvarin icinde ya da dibindeyse uyumu yuksek olsa da yanlistir: kazanc sarti aranmaz.

    Args:
        matcher: Harita eslestiricisi.
        points_base: (N, 2) tarama noktalari base_link cercevesinde [m].
        estimate: (x [m], y [m], yaw [rad]) tahmin (map).
        ratio: Tahminin uyum orani.
        windows: SearchWindow listesi, yakin once.
        rules: Kabul kosullari.

    Returns:
        (son aranan pencerenin en iyi pozu, kabul edildi mi).
    """
    x_m, y_m, yaw_rad = estimate
    best, is_better = PoseMatch(0.0, x_m, y_m, yaw_rad), False
    is_possible = matcher.can_stand_at(x_m, y_m)
    for window in windows:
        best = search_best_pose(matcher, points_base, x_m, y_m, yaw_rad, window)
        needed = required_match(math.hypot(best.x_m - x_m, best.y_m - y_m), rules.min_match,
                                rules.jump_m, rules.jump_min_match)
        # Kazanc sarti, tahmin zaten iyiyken gurultuden kaynaklanan kucuk atlamalari onler.
        is_better = best.ratio >= needed and (
            not is_possible or best.ratio >= ratio + rules.min_gain)
        if is_better:
            break
    return best, is_better


def upright_scan(ranges, angle_min: float, angle_increment: float):
    """Ters monte lidarin taramasini duz monte edilmis gibi yeniden siralar.

    Aci isaret degistirir; artan aci sirasi korunsun diye mesafeler ters cevrilir.

    Args:
        ranges: Mesafeler [m].
        angle_min: Ilk isinin acisi [rad] (lidar cercevesi).
        angle_increment: Isinlar arasi aci [rad].

    Returns:
        (mesafeler, ilk isinin acisi [rad]) base_link yonunde (solda pozitif).
    """
    flipped = list(ranges)[::-1]
    return flipped, -(angle_min + angle_increment * (len(flipped) - 1))


def scan_points_in_base(ranges, angle_min: float, angle_increment: float, range_min: float,
                        range_max: float, mount: LidarMount) -> np.ndarray:
    """Tarama (LaserScan) mesafelerini base_link duzleminde noktalara cevirir.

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
