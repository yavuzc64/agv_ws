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

"""Yaw olcegi ve isareti (saf mantik, ROS yok): IMU entegre yaw'i fiziksel donusle karsilastirir.

Referans fiziksel donustur (operatorun saydigi tam tur ve kalan aci), tekerlek odometrisi degil:
iz genisligi daha dogrulanmamis olabilir.
"""

from dataclasses import dataclass
import math
from typing import Iterable, Optional, Sequence, Tuple

MIN_TURN = 0.5
"""Olcek hesabi icin gereken en kucuk IMU donusu [rad]; daha azi bias gurultusune batar."""


def integrate_rate(samples: Sequence[Tuple[float, float]], bias: float = 0.0) -> float:
    """Yaw hizini trapez kuraliyla entegre edip toplam donusu verir.

    Args:
        samples: (zaman [s], yaw hizi [rad/s]) ciftleri, zamana gore sirali.
        bias: Her ornekten cikarilacak bias [rad/s].

    Returns:
        Toplam yaw degisimi [rad]; saat yonunun tersi pozitif.
    """
    total = 0.0
    for (t0, r0), (t1, r1) in zip(samples, samples[1:]):
        total += ((r0 - bias) + (r1 - bias)) / 2.0 * (t1 - t0)
    return total


def real_angle(full_turns: int, residual_deg: float, direction: str) -> float:
    """Operatorun olctugu fiziksel donusu isaretli aciya cevirir.

    Args:
        full_turns: Sayilan tam tur sayisi.
        residual_deg: Tam turlardan sonra kalan aci [derece, 0-360, donus yonunde].
        direction: 'ccw' (sola, pozitif) ya da 'cw' (saga, negatif).

    Returns:
        Isaretli fiziksel donus [rad].

    Raises:
        ValueError: Yon 'ccw' ya da 'cw' degilse.
    """
    if direction not in ('ccw', 'cw'):
        raise ValueError("direction must be 'ccw' or 'cw'")
    angle = math.radians(full_turns * 360.0 + residual_deg)
    return angle if direction == 'ccw' else -angle


@dataclass
class ScaleResult:
    """Bir donus kosusunun IMU ve gercek karsilastirmasi.

    Attributes:
        imu_rad: Bias dusulmus IMU entegre yaw'i [rad].
        real_rad: Fiziksel donus [rad].
        scale: Gercek / IMU orani; duzeltilmis hiz = (hiz - bias) * scale.
        sign_ok: IMU ve gercek donus ayni yonde mi (degilse eksen/TF hatasi suphesi).
    """

    imu_rad: float
    real_rad: float
    scale: float
    sign_ok: bool


def compute_scale(imu_rad: float, real_rad: float) -> ScaleResult:
    """IMU donusu ile fiziksel donus arasindaki olcek ve isareti hesaplar.

    Args:
        imu_rad: Bias dusulmus IMU yaw degisimi [rad].
        real_rad: Fiziksel donus [rad].

    Returns:
        Sonuc.

    Raises:
        ValueError: IMU donusu MIN_TURN'den kucukse.
    """
    if abs(imu_rad) < MIN_TURN:
        raise ValueError(f'IMU turn {imu_rad:.3f} rad is too small (need {MIN_TURN} rad)')
    ratio = real_rad / imu_rad
    return ScaleResult(imu_rad, real_rad, ratio, ratio > 0.0)


def combine(results: Iterable[ScaleResult]) -> Tuple[Optional[float], Optional[float], int]:
    """Birden cok kosunun olceginin ortalamasini, standart sapmasini ve sayisini verir.

    Args:
        results: Kosu sonuclari.

    Returns:
        (ortalama, standart sapma, n); sonuc yoksa (None, None, 0).
    """
    values = [r.scale for r in results]
    if not values:
        return None, None, 0
    mean = sum(values) / len(values)
    if len(values) == 1:
        return mean, 0.0, 1
    var = sum((v - mean) ** 2 for v in values) / (len(values) - 1)
    return mean, math.sqrt(var), len(values)
