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

"""Kurtarma oncesi ve sonrasi harita denetimleri (ROS'suz).

Patinajda odometri ve AMCL pozu gercekten uzaklasir. Bu yuzden takilma noktasi, son saniyelerde
saklanan pozlardan lidar taramasini haritaya en iyi oturtani secilerek bulunur; kurtulma da
ancak tarama haritaya iyi oturan bir poz takilma noktasindan yeterince uzaksa kabul edilir.
"""

from collections import deque
from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

from agv_manager.core.scan_match import (
    OccupancyMatcher, PoseMatch, search_best_pose, SearchWindow)
import numpy as np

Pose = Tuple[float, float, float]
"""(x [m], y [m], yaw [rad]), map cercevesinde."""


class PoseBuffer:
    """Normal suruste son pozlari sabit aralikla saklar; eskiler duser."""

    def __init__(self, period_s: float, size: int) -> None:
        """Bos bir tampon kurar.

        Args:
            period_s: Iki kayit arasi en kisa sure [s].
            size: Saklanan en fazla poz.
        """
        self.period_s = period_s
        self._poses: deque = deque(maxlen=size)
        self._last_s = float('-inf')

    def add(self, now_s: float, pose: Pose) -> None:
        """Aralik dolduysa pozu ekler.

        Args:
            now_s: Tekduze saat [s].
            pose: Poz.
        """
        if now_s - self._last_s >= self.period_s:
            self._poses.append(pose)
            self._last_s = now_s

    def clear(self) -> None:
        """Kayitlari siler."""
        self._poses.clear()
        self._last_s = float('-inf')

    def newest_first(self) -> List[Pose]:
        """Pozlari yeniden eskiye dondurur."""
        return list(reversed(self._poses))


def best_of(matches: Sequence[PoseMatch], tie_tolerance: float,
            preference: Sequence[float]) -> PoseMatch:
    """Uyumu esit sayilan adaylar arasindan tercih degeri en kucuk olani secer.

    Args:
        matches: Adaylar (bos olmamali).
        tie_tolerance: Bu kadar yakin uyumlar esit sayilir.
        preference: Her aday icin tercih degeri; kucuk olan secilir.

    Returns:
        Secilen aday.
    """
    top = max(match.ratio for match in matches)
    tied = [(value, index) for index, (match, value) in enumerate(zip(matches, preference))
            if match.ratio >= top - tie_tolerance]
    return matches[min(tied)[1]]


def find_anchor(matcher: OccupancyMatcher, points: np.ndarray, poses: Sequence[Pose],
                window: SearchWindow) -> PoseMatch:
    """Takilma noktasini bulur: saklanan pozlarin cevresinde taramayi en iyi oturtan poz.

    Args:
        matcher: Harita eslestiricisi.
        points: (N, 2) tarama noktalari base_link cercevesinde [m].
        poses: Aday pozlar, yeniden eskiye (bos olmamali).
        window: Her adayin cevresinde aranacak pencere.

    Returns:
        En iyi poz; esitlikte en yeni adayin cevresindeki secilir.
    """
    matches = [search_best_pose(matcher, points, *pose, window) for pose in poses]
    return best_of(matches, window.tie_tolerance, range(len(matches)))


@dataclass(frozen=True)
class EscapeCheck:
    """Kurtulma dogrulamasinin sonucu.

    Attributes:
        pose: Taramayi haritaya en iyi oturtan poz.
        distance_m: O pozun takilma noktasina uzakligi [m].
        is_localized: Uyum yeterli mi.
        is_escaped: Uyum yeterli ve takilma noktasindan yeterince uzak.
    """

    pose: PoseMatch
    distance_m: float
    is_localized: bool
    is_escaped: bool


def verify_escape(matcher: OccupancyMatcher, points: np.ndarray, estimates: Sequence[Pose],
                  anchor: Pose, window: SearchWindow, fine_window: SearchWindow,
                  min_match: float, min_distance_m: float) -> EscapeCheck:
    """Robotun takilma noktasindan gercekten uzaklastigini haritada dogrular.

    Tahminlerin cevresinde kaba aranir, bulunan poz ince aramayla iyilestirilir. Uyumu esit
    adaylardan takilma noktasina en yakini secilir: koridor gibi belirsiz yerde hayali ilerleme
    kabul edilmez.

    Args:
        matcher: Harita eslestiricisi.
        points: (N, 2) tarama noktalari base_link cercevesinde [m].
        estimates: Aranacak merkezler (guncel AMCL pozu, takilma noktasi).
        anchor: Takilma noktasi.
        window: Kaba arama penceresi.
        fine_window: Ince arama penceresi.
        min_match: Konum dogru sayilan en az uyum.
        min_distance_m: Kurtulmus sayilan en az uzaklik [m].

    Returns:
        Dogrulama sonucu.
    """
    coarse = [search_best_pose(matcher, points, *centre, window) for centre in estimates]
    candidates = coarse + [search_best_pose(
        matcher, points, match.x_m, match.y_m, match.yaw_rad, fine_window) for match in coarse]
    distances = [math.hypot(match.x_m - anchor[0], match.y_m - anchor[1])
                 for match in candidates]
    best = best_of(candidates, window.tie_tolerance, distances)
    distance_m = math.hypot(best.x_m - anchor[0], best.y_m - anchor[1])
    is_localized = best.ratio >= min_match
    return EscapeCheck(best, distance_m, is_localized,
                       is_localized and distance_m >= min_distance_m)


def heading_to_path(path: Sequence[Tuple[float, float]], pose: Pose, lookahead_m: float,
                    max_offset_rad: float) -> float:
    """Yol uzerindeki ileri bakis noktasinin robot yonune gore acisini dondurur.

    Args:
        path: Yol noktalari (x, y) [m] (map).
        pose: Robot pozu.
        lookahead_m: En yakin noktadan ileri bakilan yol uzunlugu [m].
        max_offset_rad: Dondurulen acinin siniri [rad].

    Returns:
        Aci [rad]; yol yoksa ya da hedef nokta robotun arkasindaysa 0.
    """
    if not path:
        return 0.0
    x_m, y_m, yaw_rad = pose
    index = min(range(len(path)), key=lambda i: math.dist(path[i], (x_m, y_m)))
    travelled_m = 0.0
    while index + 1 < len(path) and travelled_m < lookahead_m:
        travelled_m += math.dist(path[index], path[index + 1])
        index += 1
    bearing = math.atan2(path[index][1] - y_m, path[index][0] - x_m) - yaw_rad
    offset = math.atan2(math.sin(bearing), math.cos(bearing))
    # Yol arkadaysa ileri hamlede donmeye calismak sallamayi bozar.
    if abs(offset) > math.pi / 2.0:
        return 0.0
    return max(-max_offset_rad, min(max_offset_rad, offset))


def freer_side(matcher: OccupancyMatcher, pose: Pose,
               keepout: Optional[OccupancyMatcher] = None, range_m: float = 3.0) -> int:
    """Robotun iki yanindan haritaya gore hangisinin daha bos oldugunu dondurur.

    Her yanda 30-150 derece arasindaki isinlarin dolu ya da yasak hucreye kadarki boylari toplanir.

    Args:
        matcher: Harita eslestiricisi; bos olmayan hucre engeldir.
        pose: Robot pozu.
        keepout: Yasak bolge maskesi; dolu hucre engeldir.
        range_m: En uzun isin [m].

    Returns:
        +1 sol, -1 sag; esitse 0.
    """
    x_m, y_m, yaw_rad = pose
    radii = np.arange(matcher.resolution_m, range_m + 1e-9, matcher.resolution_m / 2.0)
    totals = []
    for side in (1.0, -1.0):
        total_m = 0.0
        for degrees in range(30, 151, 15):
            angle = yaw_rad + side * math.radians(degrees)
            world_x = x_m + radii * math.cos(angle)
            world_y = y_m + radii * math.sin(angle)
            blocked = ~matcher.is_free(world_x, world_y)
            if keepout is not None:
                blocked |= keepout.is_occupied(world_x, world_y)
            total_m += float(radii[np.argmax(blocked)]) if blocked.any() else range_m
        totals.append(total_m)
    left_m, right_m = totals
    if abs(left_m - right_m) < matcher.resolution_m:
        return 0
    return 1 if left_m > right_m else -1


def front_keepout_m(keepout: OccupancyMatcher, pose: Pose, body_length_m: float,
                    body_width_m: float, range_m: float = 2.0) -> float:
    """Govdenin on kenarindan ilk yasak hucreye kadar olan uzakligi dondurur.

    Args:
        keepout: Yasak bolge maskesi.
        pose: Robot pozu.
        body_length_m: Govde boyu [m].
        body_width_m: Govde eni [m].
        range_m: Bakilan en uzak mesafe [m].

    Returns:
        Uzaklik [m]; menzilde yasak hucre yoksa ya da robot merkezi zaten yasaktaysa -1.
    """
    x_m, y_m, yaw_rad = pose
    if keepout.is_occupied(np.array([x_m]), np.array([y_m]))[0]:
        return -1.0
    step_m = keepout.resolution_m / 2.0
    side = np.arange(-body_width_m / 2.0, body_width_m / 2.0 + 1e-9, step_m)
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    for ahead_m in np.arange(0.0, range_m + 1e-9, step_m):
        along = body_length_m / 2.0 + ahead_m
        if keepout.is_occupied(x_m + c * along - s * side, y_m + s * along + c * side).any():
            return float(ahead_m)
    return -1.0


def is_rear_clear(matcher: OccupancyMatcher, pose: Pose, body_length_m: float,
                  body_width_m: float, distance_m: float,
                  keepout: Optional[OccupancyMatcher] = None) -> bool:
    """Govdenin arkasindaki seridin haritada bos olup olmadigini dondurur.

    Args:
        matcher: Harita eslestiricisi; bos olmayan (dolu ya da bilinmeyen) hucre engeldir.
        pose: Robot pozu (base_link).
        body_length_m: Govde boyu [m].
        body_width_m: Govde eni [m].
        distance_m: Arka kenardan geriye bos olmasi gereken uzaklik [m].
        keepout: Yasak bolge maskesi; dolu hucre engeldir.

    Returns:
        Serit bossa True.
    """
    step_m = matcher.resolution_m / 2.0
    along = np.arange(-body_length_m / 2.0 - distance_m, -body_length_m / 2.0 + 1e-9, step_m)
    side = np.arange(-body_width_m / 2.0, body_width_m / 2.0 + 1e-9, step_m)
    along_grid, side_grid = (grid.ravel() for grid in np.meshgrid(along, side))
    x_m, y_m, yaw_rad = pose
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    world_x = x_m + c * along_grid - s * side_grid
    world_y = y_m + s * along_grid + c * side_grid
    if not matcher.is_free(world_x, world_y).all():
        return False
    return keepout is None or not keepout.is_occupied(world_x, world_y).any()
