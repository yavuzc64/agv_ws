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

"""Yere sabitlenen iki kalemin lidar okumalarindan bitis pozu (saf mantik; ROS yok).

Aci olcer yoktur: operator lidar goruntusunde her kalemin mesafesini ve acisini okur
(T4'teki gibi). Kalemler kosular boyunca oynamaz. Bir kosunun baslangic ve bitis okumalarindan
aracin baslangic cercevesindeki bitis pozu (x, y, yon) bulunur. Tek kalem yetmez: iki denklem,
uc bilinmeyen; ikinci kalem yonu verir ve kalemler arasi mesafe okuma hatasini yakalar.

Aci isareti: 0 = lidarin tam onu, arti = aracin solu (T4 kalem okumalariyla dogrulandi).
"""

from dataclasses import dataclass
import math
from typing import List, Sequence, Tuple

from .calib_math import wrap_angle

Point = Tuple[float, float]
Reading = Tuple[float, float]
"""Tek kalem okumasi: (lidardan mesafe [m], aci [derece], arti = aracin solu)."""

PenPair = Tuple[Reading, Reading]
"""K1 ve K2 okumalari, her zaman ayni sirada."""

MAX_SPACING_MISMATCH_M = 0.03
"""Kalemler arasi mesafenin baslangictakinden sapabilecegi sinir [m]. Okuma cozunurlugu
1 cm mesafe ve 0.5 derece aci; 2 m uzaklikta bu yaklasik 2 cm yanal belirsizlik eder, uzeri
pay. Asilirsa bir okuma yanlis ya da kalem oynamis demektir (kalemler sabit)."""

MIN_PEN_SPACING_M = 1.0
"""Kalemler bundan yakinsa yon hassasiyeti duser [m]: 3 cm konum hatasi 1 m'de 1.7 derece."""

MIN_PATH_CLEARANCE_M = 0.6
"""Kalemin planlanan kare yoluna (base_link) en az uzakligi [m]. Govde 0.60 x 0.60 m
(robot.yaml), yari kosegeni 0.42 m; kapali cevrim yol sapmasi icin pay eklendi."""


@dataclass
class LidarMount:
    """Lidarin base_link'e gore duzlem konumu.

    Attributes:
        x_m: Ileri konum [m].
        y_m: Sola konum [m].
        yaw_rad: Yon [rad], saat yonunun tersi arti.
    """

    x_m: float
    y_m: float
    yaw_rad: float


@dataclass
class PenPose:
    """Kalem okumalarindan cikan bitis pozu (kosunun baslangic cercevesinde, base_link).

    Attributes:
        x_m: Ileri konum [m].
        y_m: Sola konum [m].
        heading_deg: Yon [derece], saat yonunun tersi arti, (-180, 180].
        spacing_m: Baslangic okumasindan kalemler arasi mesafe [m].
        spacing_mismatch_m: Bitisteki kalem arasi mesafe eksi baslangictaki [m].
    """

    x_m: float
    y_m: float
    heading_deg: float
    spacing_m: float
    spacing_mismatch_m: float

    @property
    def is_consistent(self) -> bool:
        """Kalemler arasi mesafe baslangictakiyle uyusuyor mu (okuma hatasi yok mu)."""
        return abs(self.spacing_mismatch_m) <= MAX_SPACING_MISMATCH_M


def normalize_bearing_deg(bearing_deg: float) -> float:
    """Okunan aciyi (-180, 180] araligina getirir; 332 derece -28 olur."""
    return math.degrees(wrap_angle(math.radians(bearing_deg)))


def pen_in_base(reading: Reading, mount: LidarMount) -> Point:
    """Tek kalem okumasini base_link cercevesinde noktaya cevirir.

    Args:
        reading: (mesafe [m], aci [derece]) lidar cercevesinde.
        mount: Lidarin base_link'e gore konumu.

    Returns:
        Kalemin (x, y) konumu [m], base_link cercevesinde.
    """
    distance_m, bearing_deg = reading
    angle = math.radians(bearing_deg) + mount.yaw_rad
    return (mount.x_m + distance_m * math.cos(angle),
            mount.y_m + distance_m * math.sin(angle))


def pen_spacing_m(pair: PenPair, mount: LidarMount) -> float:
    """Iki kalem arasi mesafeyi [m] tek okumadan hesaplar."""
    p1, p2 = (pen_in_base(r, mount) for r in pair)
    return math.hypot(p2[0] - p1[0], p2[1] - p1[1])


def pose_from_pens(start: PenPair, end: PenPair, mount: LidarMount) -> PenPose:
    """Baslangic ve bitis okumalarindan aracin bitis pozunu baslangic cercevesinde bulur.

    Kalem dunyada sabittir: s_i = R(yon) e_i + t. Yon iki kalemi birlestiren vektorun
    donusunden, t kalemlerin agirlik merkezinden gelir. Lidar montaj hatasi (kol, yaw)
    baslangic ve bitis pozu yakin oldugu icin sonuca yalnizca ikinci dereceden girer.

    Args:
        start: Kosu baslangicindaki K1, K2 okumalari.
        end: Kosu bitisindeki K1, K2 okumalari.
        mount: Lidarin base_link'e gore konumu.

    Returns:
        Bitis pozu ve kalem arasi mesafe tutarliligi.

    Raises:
        ValueError: Kalemler ust uste gorunuyorsa (yon tanimsiz).
    """
    s1, s2 = (pen_in_base(r, mount) for r in start)
    e1, e2 = (pen_in_base(r, mount) for r in end)
    vs = (s2[0] - s1[0], s2[1] - s1[1])
    ve = (e2[0] - e1[0], e2[1] - e1[1])
    span_start, span_end = math.hypot(*vs), math.hypot(*ve)
    if min(span_start, span_end) < 1e-3:
        raise ValueError('pens K1 and K2 coincide; heading is undefined')
    heading = wrap_angle(math.atan2(vs[1], vs[0]) - math.atan2(ve[1], ve[0]))
    c, s = math.cos(heading), math.sin(heading)
    # Agirlik merkezi, iki kalemin okuma hatasini esit paylastirir.
    cs = ((s1[0] + s2[0]) / 2.0, (s1[1] + s2[1]) / 2.0)
    ce = ((e1[0] + e2[0]) / 2.0, (e1[1] + e2[1]) / 2.0)
    x_m = cs[0] - (c * ce[0] - s * ce[1])
    y_m = cs[1] - (s * ce[0] + c * ce[1])
    return PenPose(x_m, y_m, math.degrees(heading), span_start, span_end - span_start)


def square_corners(side_m: float, direction: str) -> List[Point]:
    """Odometriyle surulen karenin kose noktalarini baslangic cercevesinde verir.

    Args:
        side_m: Kare kenari [m].
        direction: 'ccw' (kare solda) ya da 'cw' (kare sagda).

    Returns:
        Baslangic dahil bes nokta; son nokta baslangictir.
    """
    left = side_m if direction == 'ccw' else -side_m
    return [(0.0, 0.0), (side_m, 0.0), (side_m, left), (0.0, left), (0.0, 0.0)]


def _distance_to_segment(p: Point, a: Point, b: Point) -> float:
    """Noktanin bir dogru parcasina en kisa uzakligi [m]."""
    ab = (b[0] - a[0], b[1] - a[1])
    length2 = ab[0] ** 2 + ab[1] ** 2
    t = 0.0 if length2 < 1e-12 else max(0.0, min(1.0, (
        (p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / length2))
    return math.hypot(p[0] - a[0] - t * ab[0], p[1] - a[1] - t * ab[1])


def path_clearance_m(point: Point, corners: Sequence[Point]) -> float:
    """Noktanin kose noktalariyla verilen yola en kisa uzakligi [m]."""
    return min(_distance_to_segment(point, a, b) for a, b in zip(corners, corners[1:]))


def describe_reading(pair: PenPair, mount: LidarMount) -> List[str]:
    """Okumalarin base_link konumlarini ve kalem arasi mesafeyi satirlar olarak yazar."""
    lines = []
    for name, reading in zip(('K1', 'K2'), pair):
        x, y = pen_in_base(reading, mount)
        lines.append(f'  {name}: {reading[0] * 100.0:.1f} cm, {reading[1]:+.1f} derece -> '
                     f'base_link x={x:+.3f} m, y={y:+.3f} m')
    spacing = pen_spacing_m(pair, mount)
    lines.append(f'  Kalemler arasi: {spacing:.3f} m')
    if spacing < MIN_PEN_SPACING_M:
        lines.append(f'  DIKKAT: kalemler {MIN_PEN_SPACING_M:.1f} m den yakin; yon hassasiyeti '
                     'duser. Mumkunse kalemleri farkli yonlere, birbirinden uzak koyun.')
    return lines


def describe_pose(pose: PenPose) -> List[str]:
    """Hesaplanan bitis pozunu ve tutarlilik kontrolunu satirlar olarak yazar."""
    lines = [
        'Kalemlerden hesap (bu kosunun baslangic cercevesinde, base_link):',
        f'  Bitis: x={pose.x_m:+.3f} m (ileri +), y={pose.y_m:+.3f} m (sol +), '
        f'yon={pose.heading_deg:+.2f} derece (+ = sola donuk)',
        f'  Kontrol: kalem arasi mesafe bitis - baslangic = '
        f'{pose.spacing_mismatch_m * 100.0:+.1f} cm',
    ]
    if pose.is_consistent:
        lines.append('  Kontrol TAMAM: kalem arasi mesafe baslangictakiyle uyusuyor.')
    else:
        lines.append(f'  DIKKAT: fark {MAX_SPACING_MISMATCH_M * 100.0:.0f} cm sinirini asti; bir '
                     'okuma yanlis olabilir ya da kalem oynamis olabilir.')
    return lines
