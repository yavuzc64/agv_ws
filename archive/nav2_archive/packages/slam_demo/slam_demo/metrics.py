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

"""Kayittan saglik olcutlerini hesaplayan saf fonksiyonlar (ROS gerektirmez).

Pozlar 2B'dir (x, y, yaw). Zaman ekseni bag'e kayit anidir, TF damgasi degil: slam_toolbox
map -> odom damgasini transform_timeout kadar ileri tarihli basar.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

import numpy as np

JUMP_TRANSLATION_M = 0.05
"""Bu kadar ani map -> odom oteleme degisimi sicrama sayilir [m]."""
JUMP_YAW_RAD = math.radians(2.0)
"""Bu kadar ani map -> odom yaw degisimi sicrama sayilir [rad]."""
PATH_MIN_STEP_M = 0.05
"""Yol toplanirken yok sayilan titresim siniri [m]."""
YAW_MIN_STEP_RAD = math.radians(1.0)
"""Donus toplanirken yok sayilan titresim siniri [rad]."""
DRIFT_MIN_PATH_M = 1.0
"""Yol basina kayma bu yoldan once hesaplanmaz; kisa yolda oran anlamsiz buyur [m]."""


@dataclass
class PoseSeries:
    """Zamana gore 2B poz dizisi.

    Attributes:
        time_s: Zaman [s].
        x_m: x [m].
        y_m: y [m].
        yaw_rad: Yaw [rad].
    """

    time_s: np.ndarray
    x_m: np.ndarray
    y_m: np.ndarray
    yaw_rad: np.ndarray

    def __len__(self) -> int:
        """Ornek sayisini verir."""
        return int(self.time_s.size)


@dataclass
class RateStats:
    """Bir topic'in hiz ve aralik istatistikleri.

    Attributes:
        count: Mesaj sayisi.
        mean_hz: Ortalama hiz [Hz].
        median_gap_s: Medyan mesaj araligi [s].
        p99_gap_s: Yuzde 99'luk mesaj araligi [s].
        max_gap_s: En buyuk mesaj araligi [s].
    """

    count: int
    mean_hz: float
    median_gap_s: float
    p99_gap_s: float
    max_gap_s: float


def rate_stats(times_s: np.ndarray) -> Optional[RateStats]:
    """Mesaj zamanlarindan hiz istatistigi cikarir.

    Args:
        times_s: Artan mesaj zamanlari [s].

    Returns:
        Istatistikler; ikiden az mesaj varsa None.
    """
    if times_s.size < 2:
        return None
    gaps = np.diff(times_s)
    span = float(times_s[-1] - times_s[0])
    return RateStats(
        count=int(times_s.size),
        mean_hz=(times_s.size - 1) / span if span > 0 else 0.0,
        median_gap_s=float(np.median(gaps)),
        p99_gap_s=float(np.percentile(gaps, 99)),
        max_gap_s=float(gaps.max()),
    )


def count_gaps(times_s: np.ndarray, period_s: float, factor: float = 3.0) -> int:
    """Beklenen periyodun katini asan mesaj araliklarini sayar.

    Args:
        times_s: Artan mesaj zamanlari [s].
        period_s: Beklenen periyot [s].
        factor: Kopukluk sayilacak periyot kati.

    Returns:
        Kopukluk sayisi.
    """
    if times_s.size < 2 or period_s <= 0:
        return 0
    return int(np.count_nonzero(np.diff(times_s) > factor * period_s))


def compose_poses(map_odom: PoseSeries, odom_base: PoseSeries) -> PoseSeries:
    """Haritadaki pozu (map -> base_link) map -> odom ve odom -> base_link'ten uretir.

    Args:
        map_odom: map -> odom dizisi.
        odom_base: odom -> base_link dizisi.

    Returns:
        odom_base zamanlarinda map -> base_link; ilk map -> odom'dan onceki ornekler atilir.
    """
    if len(map_odom) == 0 or len(odom_base) == 0:
        return PoseSeries(*(np.empty(0) for _ in range(4)))
    # Son bilinen map -> odom tutulur: duzeltme adim adim gelir, araya yayilmaz.
    index = np.searchsorted(map_odom.time_s, odom_base.time_s, side='right') - 1
    keep = index >= 0
    index = index[keep]
    yaw = map_odom.yaw_rad[index]
    odom_x, odom_y = odom_base.x_m[keep], odom_base.y_m[keep]
    # SE(2) carpimi: p_map = R(yaw) * p_odom + t.
    return PoseSeries(
        odom_base.time_s[keep],
        map_odom.x_m[index] + np.cos(yaw) * odom_x - np.sin(yaw) * odom_y,
        map_odom.y_m[index] + np.sin(yaw) * odom_x + np.cos(yaw) * odom_y,
        yaw + odom_base.yaw_rad[keep],
    )


def relative_to_start(series: PoseSeries) -> PoseSeries:
    """Pozlari ilk ornegin cercevesine tasir.

    Args:
        series: Poz dizisi; bos olmamali.

    Returns:
        Ilk ornegi (0, 0, 0) olan poz dizisi.
    """
    yaw0 = series.yaw_rad[0]
    dx = series.x_m - series.x_m[0]
    dy = series.y_m - series.y_m[0]
    # Ters donme: p_baslangic = R(-yaw0) * (p - p0).
    return PoseSeries(
        series.time_s,
        np.cos(yaw0) * dx + np.sin(yaw0) * dy,
        -np.sin(yaw0) * dx + np.cos(yaw0) * dy,
        series.yaw_rad - yaw0,
    )


def cumulative_path_m(series: PoseSeries, min_step_m: float = PATH_MIN_STEP_M) -> np.ndarray:
    """Her ornek icin o ana kadarki yolu verir, titresimi saymadan.

    Args:
        series: Poz dizisi.
        min_step_m: Son sayilan noktadan bu kadar uzaklasinca yol eklenir [m].

    Returns:
        Ornek basina toplam yol [m].
    """
    path = np.zeros(len(series))
    total = 0.0
    if len(series) == 0:
        return path
    anchor_x, anchor_y = series.x_m[0], series.y_m[0]
    for i in range(len(series)):
        step = math.hypot(series.x_m[i] - anchor_x, series.y_m[i] - anchor_y)
        if step >= min_step_m:
            total += step
            anchor_x, anchor_y = series.x_m[i], series.y_m[i]
        path[i] = total
    return path


def total_yaw_rad(series: PoseSeries, min_step_rad: float = YAW_MIN_STEP_RAD) -> float:
    """Yon gozetmeksizin toplam donusu verir, titresimi saymadan.

    Args:
        series: Poz dizisi.
        min_step_rad: Son sayilan yondan bu kadar ayrilinca donus eklenir [rad].

    Returns:
        Toplam donus [rad].
    """
    if len(series) == 0:
        return 0.0
    yaw = np.unwrap(series.yaw_rad)
    total = 0.0
    anchor = yaw[0]
    for value in yaw:
        if abs(value - anchor) >= min_step_rad:
            total += abs(value - anchor)
            anchor = value
    return total


def ratio_error_pct(odom_value: float, slam_value: float, minimum: float) -> Optional[float]:
    """Odometri toplaminin SLAM toplamindan sapmasini verir.

    Args:
        odom_value: Odometri toplami.
        slam_value: SLAM toplami, referans.
        minimum: Bundan kisa olcum degerlendirilmez.

    Returns:
        Isaretsiz sapma [yuzde]; olcum kisaysa None.
    """
    if slam_value < minimum:
        return None
    return abs(odom_value / slam_value - 1.0) * 100.0


def find_jumps(map_odom: PoseSeries) -> Tuple[int, float, float]:
    """Harita duzeltmesindeki (map -> odom) ani degisimleri bulur.

    Args:
        map_odom: map -> odom dizisi.

    Returns:
        Sicrama sayisi, en buyuk oteleme degisimi [m], en buyuk yaw degisimi [rad].
    """
    if len(map_odom) < 2:
        return 0, 0.0, 0.0
    translation = np.hypot(np.diff(map_odom.x_m), np.diff(map_odom.y_m))
    yaw = np.abs(np.diff(np.unwrap(map_odom.yaw_rad)))
    jumps = (translation > JUMP_TRANSLATION_M) | (yaw > JUMP_YAW_RAD)
    return int(np.count_nonzero(jumps)), float(translation.max()), float(yaw.max())


def stationary_jitter(series: PoseSeries) -> Tuple[float, float]:
    """Duran robotta pozun tepe-tepe degisimini verir.

    Args:
        series: Poz dizisi; bos olmamali.

    Returns:
        En buyuk konum farki [m] ve yaw farki [rad].
    """
    yaw = np.unwrap(series.yaw_rad)
    extent = math.hypot(float(np.ptp(series.x_m)), float(np.ptp(series.y_m)))
    return extent, float(np.ptp(yaw))


def worst_drift_per_m(odom: PoseSeries, slam: PoseSeries) -> Optional[Tuple[float, float]]:
    """Odometri ile SLAM arasindaki farkin yola oraninin en kotusunu verir.

    Args:
        odom: Baslangic cercevesinde odometri pozlari.
        slam: Ayni zamanlarda, baslangic cercevesinde SLAM pozlari.

    Returns:
        En kotu konum farki [m/m] ve yaw farki [rad/m]; yol kisaysa None.
    """
    path = cumulative_path_m(slam)
    valid = path >= DRIFT_MIN_PATH_M
    if not np.any(valid):
        return None
    position = np.hypot(odom.x_m - slam.x_m, odom.y_m - slam.y_m)
    yaw = np.abs(np.unwrap(odom.yaw_rad) - np.unwrap(slam.yaw_rad))
    return float(np.max(position[valid] / path[valid])), float(np.max(yaw[valid] / path[valid]))


def return_error(
    slam_end: Tuple[float, float, float], mark_end: Tuple[float, float, float]
) -> Tuple[float, float]:
    """SLAM bitis pozunu yerdeki isaretten olculen pozla karsilastirir.

    Args:
        slam_end: Baslangic cercevesinde SLAM (x [m], y [m], yaw [rad]).
        mark_end: Ayni cercevede isaretten olculen (x [m], y [m], yaw [rad]).

    Returns:
        Konum hatasi [m] ve isaretsiz yaw hatasi [rad].
    """
    yaw_difference = slam_end[2] - mark_end[2]
    wrapped = math.atan2(math.sin(yaw_difference), math.cos(yaw_difference))
    return math.hypot(slam_end[0] - mark_end[0], slam_end[1] - mark_end[1]), abs(wrapped)


def wall_errors(pairs: List[Tuple[float, float]]) -> Optional[Tuple[float, float]]:
    """Harita ve lazer metre duvar mesafelerinin en kotu farkini verir.

    Args:
        pairs: (lazer metre [m], harita [m]) ciftleri.

    Returns:
        En kotu fark [yuzde] ve [m]; cift yoksa None.
    """
    if not pairs:
        return None
    percent = max(abs(item[1] - item[0]) / item[0] * 100.0 for item in pairs)
    meters = max(abs(item[1] - item[0]) for item in pairs)
    return percent, meters


def grade(value: Optional[float], green: float, yellow: float) -> str:
    """Olcumu esiklere gore derecelendirir.

    Args:
        value: Olcum; yoksa None.
        green: Yesilin ust siniri.
        yellow: Sarinin ust siniri.

    Returns:
        YESIL, SARI, KIRMIZI veya OLCUM YOK.
    """
    if value is None:
        return 'OLCUM YOK'
    if value <= green:
        return 'YESIL'
    return 'SARI' if value <= yellow else 'KIRMIZI'
