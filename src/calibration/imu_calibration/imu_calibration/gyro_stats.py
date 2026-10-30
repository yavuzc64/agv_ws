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

"""Duragan jiroskop bias ve gurultu kestirimi (saf mantik, ROS yok)."""

from dataclasses import dataclass
import math
from typing import Sequence, Tuple

DEFAULT_MAX_STD = 0.01
"""Duragan sayilmak icin en buyuk ornek standart sapmasi [rad/s] (yaklasik 0.6 derece/s)."""

DEFAULT_MAX_HALF_DIFF = 0.005
"""Pencerenin iki yarisinin ortalamalari arasindaki en buyuk fark [rad/s]."""

MIN_SAMPLES = 100
"""Guvenilir kestirim icin en az ornek sayisi."""


class RunningStats:
    """Welford yontemiyle ortalama ve varyansi tek geciste, sayisal kararli hesaplar."""

    def __init__(self) -> None:
        """Bos istatistik kurar."""
        self.n = 0
        self.mean = 0.0
        self._m2 = 0.0

    def add(self, value: float) -> None:
        """Bir ornek ekler."""
        self.n += 1
        delta = value - self.mean
        self.mean += delta / self.n
        self._m2 += delta * (value - self.mean)

    @property
    def variance(self) -> float:
        """Orneklem varyansi [birim^2]; ikiden az ornekte 0."""
        return self._m2 / (self.n - 1) if self.n > 1 else 0.0

    @property
    def std(self) -> float:
        """Orneklem standart sapmasi."""
        return math.sqrt(self.variance)


@dataclass
class BiasResult:
    """Duragan pencerenin sonucu.

    Attributes:
        bias: Yaw hizi ortalamasi = bias [rad/s].
        std: Ornek standart sapmasi [rad/s].
        variance: Ornek varyansi [(rad/s)^2]; EKF kovaryansi icin.
        n: Ornek sayisi.
        duration: Pencere suresi [s].
        stationary: Pencere duragan kabul edildi mi.
        reason: Duragan degilse nedeni, aksi halde bos.
    """

    bias: float
    std: float
    variance: float
    n: int
    duration: float
    stationary: bool
    reason: str

    @property
    def drift_deg_per_min(self) -> float:
        """Bias duzeltilmezse yaw'in dakikada kayacagi aci [derece]."""
        return math.degrees(self.bias) * 60.0


def estimate_bias(samples: Sequence[Tuple[float, float]], max_std: float = DEFAULT_MAX_STD,
                  max_half_diff: float = DEFAULT_MAX_HALF_DIFF) -> BiasResult:
    """Duragan penceredeki yaw hizi orneklerinden bias ve gurultuyu kestirir.

    Args:
        samples: (zaman [s], yaw hizi [rad/s]) ciftleri, zamana gore sirali.
        max_std: Duragan sayilmak icin en buyuk standart sapma [rad/s].
        max_half_diff: Iki yarinin ortalamalari arasinda izin verilen en buyuk fark [rad/s];
            pencere sirasinda robot kipirdadiysa ya da bias hizla kaydiysa asilir.

    Returns:
        Sonuc; duragan degilse stationary False ve reason dolu (bias yine de hesaplanir).

    Raises:
        ValueError: Hic ornek yoksa.
    """
    if not samples:
        raise ValueError('no samples')
    stats = RunningStats()
    for _, rate in samples:
        stats.add(rate)
    half = len(samples) // 2
    first, second = RunningStats(), RunningStats()
    for i, (_, rate) in enumerate(samples):
        (first if i < half else second).add(rate)
    duration = samples[-1][0] - samples[0][0]
    reason = ''
    if stats.n < MIN_SAMPLES:
        reason = f'only {stats.n} samples (need {MIN_SAMPLES})'
    elif stats.std > max_std:
        reason = f'std {stats.std:.4f} rad/s above {max_std} (robot moving?)'
    elif half > 0 and abs(first.mean - second.mean) > max_half_diff:
        reason = f'mean changed by {abs(first.mean - second.mean):.4f} rad/s inside the window'
    return BiasResult(stats.mean, stats.std, stats.variance, stats.n, duration,
                      reason == '', reason)
