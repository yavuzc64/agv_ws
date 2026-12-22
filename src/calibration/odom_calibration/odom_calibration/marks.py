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

"""Yerdeki isaretlerden bitis pozu (saf mantik; ROS ve girdi/cikti yok).

Aci olcer yoktur: operator, koseden once yere cizilen baslangic cizgilerine gore bitis
isaretlerinin (B_sol, B_sag) koordinatlarini serit/lazerle olcer. Burada bu iki noktadan aracin
orta noktasi, yonu ve donus merkezi kaymasi cikarilir.

Baslangic cercevesi: orijin A_sol ile A_sag isaretlerinin orta noktasi, y ekseni A_sag'dan A_sol'a
(sola), x ekseni ona dik ve aracin baslangictaki onune dogrudur (REP-103).
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

from .calib_math import wrap_angle

Point = Tuple[float, float]

MAX_TRACK_MISMATCH_M = 0.005
"""Bitis isaretleri arasi mesafenin baslangictakinden sapabilecegi sinir [m]; serit +-2 mm'nin
yaklasik iki kati. Asilirsa bir okuma yanlis demektir (arac katidir, isaret mesafesi degismez)."""


@dataclass
class MarkPose:
    """Bitis isaretlerinden cikan poz (baslangic cercevesinde).

    Attributes:
        x_m: Orta nokta x [m], baslangictaki one dogru arti.
        y_m: Orta nokta y [m], sola dogru arti.
        heading_deg: Yon [derece], saat yonunun tersi arti, (-180, 180].
        center_shift_m: Orta noktanin baslangic orta noktasina uzakligi [m].
        track_mismatch_m: Hesaplanan |B_sol B_sag| eksi baslangictaki |A_sol A_sag| [m].
    """

    x_m: float
    y_m: float
    heading_deg: float
    center_shift_m: float
    track_mismatch_m: float

    @property
    def is_consistent(self) -> bool:
        """Isaret mesafesi baslangictakiyle uyusuyor mu (okuma hatasi yok mu)."""
        return abs(self.track_mismatch_m) <= MAX_TRACK_MISMATCH_M


def pose_from_marks(track_m: float, left_xy: Point, right_xy: Point) -> MarkPose:
    """B_sol ve B_sag isaretlerinin koordinatlarindan aracin bitis pozunu hesaplar.

    Args:
        track_m: Baslangicta olculen |A_sol A_sag| [m] (isaretler arasi, dis yuz mesafesi).
        left_xy: B_sol (x, y) [m], baslangic cercevesinde.
        right_xy: B_sag (x, y) [m], baslangic cercevesinde.

    Returns:
        Orta nokta, yon, merkez kaymasi ve isaret mesafesi tutarsizligi.

    Raises:
        ValueError: Iki isaret ust uste ise (yon tanimsiz).
    """
    dx = left_xy[0] - right_xy[0]
    dy = left_xy[1] - right_xy[1]
    span = math.hypot(dx, dy)
    if span < 1e-6:
        raise ValueError('B_sol and B_sag are at the same point')
    x_m = (left_xy[0] + right_xy[0]) / 2.0
    y_m = (left_xy[1] + right_xy[1]) / 2.0
    # Yon 0 iken B_sol - B_sag vektoru +y'yi gosterir; yon psi ise (-sin psi, cos psi)'dir.
    heading_deg = math.degrees(math.atan2(-dx, dy))
    return MarkPose(x_m, y_m, heading_deg, math.hypot(x_m, y_m), span - track_m)


def x_from_wheel_distance(distance_m: float, y_m: float, start_y_m: float) -> Optional[float]:
    """Bir isaretin x degerini, baslangic isaretine uzakligi ve y'sinden turetir.

    Args:
        distance_m: |A B| [m] (A baslangic, B bitis isareti, ayni taraf).
        y_m: B isaretinin y'si [m].
        start_y_m: A isaretinin y'si [m]: A_sol icin +track/2, A_sag icin -track/2.

    Returns:
        x [m] (isaretsiz, buyukluk); mesafe y farkindan kisaysa (okuma hatasi) None.
    """
    radicand = distance_m ** 2 - (y_m - start_y_m) ** 2
    if radicand < 0.0:
        return None
    return math.sqrt(radicand)


def spin_residual_deg(heading_deg: float, direction: str) -> float:
    """Isaretlerden bulunan yonu, donus yonunde isaretli kalan aciya cevirir.

    Args:
        heading_deg: pose_from_marks yonu [derece], saat yonunun tersi arti.
        direction: 'ccw' (sola) ya da 'cw' (saga) donus.

    Returns:
        Kalan aci [derece]; donus yonunde arti, tam turun gerisindeyse eksi, (-180, 180].
    """
    signed = heading_deg if direction == 'ccw' else -heading_deg
    return math.degrees(wrap_angle(math.radians(signed)))


def describe(track_m: float, left_xy: Point, right_xy: Point, pose: MarkPose) -> List[str]:
    """Hesabin adimlarini operatorun okuyabilecegi satirlar olarak yazar.

    Args:
        track_m: Baslangictaki |A_sol A_sag| [m].
        left_xy: B_sol (x, y) [m].
        right_xy: B_sag (x, y) [m].
        pose: pose_from_marks sonucu.

    Returns:
        Metin satirlari (Turkce, ASCII).
    """
    lines = [
        'Isaretlerden hesap (baslangic cizgilerine gore; fark hesabini program yapar):',
        f'  B_sol  : x={left_xy[0]:+.3f} m, y={left_xy[1]:+.3f} m',
        f'  B_sag  : x={right_xy[0]:+.3f} m, y={right_xy[1]:+.3f} m',
        f'  Arac orta noktasi : x={pose.x_m:+.3f} m (ileri +), y={pose.y_m:+.3f} m (sol +)',
        f'  Arac yonu         : {pose.heading_deg:+.2f} derece (+ = sola donuk)',
        f'  Baslangica uzaklik: {pose.center_shift_m:.3f} m',
        '  Kontrol: |B_sol B_sag| hesaplanan - |A_sol A_sag| olculen = '
        f'{pose.track_mismatch_m * 1000.0:+.1f} mm',
    ]
    if pose.is_consistent:
        lines.append('  Kontrol TAMAM: isaret mesafesi baslangictakiyle uyusuyor.')
    else:
        lines.append(f'  DIKKAT: fark {MAX_TRACK_MISMATCH_M * 1000.0:.0f} mm sinirini asti; '
                     'bir okuma yanlis olabilir. Olcumleri yeniden kontrol edin '
                     f'(|A_sol A_sag| = {track_m:.3f} m).')
    return lines
