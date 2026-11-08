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

"""Tekerlek patinaj algilayici (saf mantik, ROS yok).

Tekerlek ve jiroskop ayni yaw hizini olcer. Aralarindaki fark (inovasyon) normalde yalniz
gurultudur; tekerlek patinaj yapinca fark kalici hale gelir. Algilayici, farkin kisa penceredeki
ortalamasinin normalize karesini (NIS) hesaplar ve esigi asinca "patinaj" der. Jiroskop
donusteki kaymayi gorur; duz giderken iki tekerlegin birlikte kaymasini (ileri hiz hatasi) gormez.

Fark beyaz gurultu degildir: tekerlek hizi yavas dalgalanir (ardisik orneklerin korelasyonu 0.92,
0.2 sn sonra 0.33). Bu yuzden pencere ortalamasinin gercek dagilimi (window_mean_sigma) olculur
ve NIS bununla normalize edilir; ornek sayisina bolunerek kucultulmez.
"""

from collections import deque
from typing import Deque, Optional, Sequence, Tuple


def mean_between(samples: Sequence[Tuple[float, float]], start: float, end: float
                 ) -> Optional[float]:
    """Zaman damgasi (start, end] araliginda kalan degerlerin ortalamasini verir.

    Args:
        samples: (zaman, deger) ciftleri; zamana gore artan sirada.
        start: Aralik basi [s], dahil degil.
        end: Aralik sonu [s], dahil.

    Returns:
        Ortalama; aralikta ornek yoksa None.
    """
    values = [v for t, v in samples if start < t <= end]
    if not values:
        return None
    return sum(values) / len(values)


class SlipDetector:
    """Inovasyonun NIS'ine bakan, histerezisli patinaj algilayici."""

    def __init__(self, window_mean_sigma: float, window_s: float, nis_on: float,
                 nis_off: float, hold_off_s: float, min_samples: int = 3) -> None:
        """Algilayiciyi kurar.

        Args:
            window_mean_sigma: Normal durumda farkin pencere ortalamasinin standart sapmasi
                [rad/s]; sabit hizli donus verisinden olculur.
            window_s: Farkin ortalamasinin alindigi pencere [s].
            nis_on: Bu NIS asilirsa patinaj baslar (NIS = (ortalama / sigma)^2; 25 = 5 sigma).
            nis_off: Patinaj bitmesi icin NIS'in altina inmesi gereken deger.
            hold_off_s: NIS nis_off altinda bu sure kalirsa patinaj biter [s].
            min_samples: Karar icin penceredeki en az ornek sayisi.

        Raises:
            ValueError: Sigma ya da sureler sifir/negatifse ya da nis_off >= nis_on ise.
        """
        if window_mean_sigma <= 0.0 or window_s <= 0.0 or hold_off_s < 0.0 or min_samples < 1:
            raise ValueError('window_mean_sigma and window_s must be > 0, hold_off_s >= 0')
        if not 0.0 <= nis_off < nis_on:
            raise ValueError('need 0 <= nis_off < nis_on')
        self.window_mean_sigma = window_mean_sigma
        self.window_s = window_s
        self.nis_on = nis_on
        self.nis_off = nis_off
        self.hold_off_s = hold_off_s
        self.min_samples = min_samples
        self.nis = 0.0
        self.is_slipping = False
        self._window: Deque[Tuple[float, float]] = deque()
        self._below_since: Optional[float] = None

    def update(self, stamp: float, residual: float) -> bool:
        """Yeni bir fark olcumu ekler ve patinaj durumunu verir.

        Args:
            stamp: Olcum zamani [s].
            residual: Tekerlek yaw hizi eksi jiroskop yaw hizi [rad/s].

        Returns:
            Patinaj var mi.
        """
        self._window.append((stamp, residual))
        while self._window and self._window[0][0] <= stamp - self.window_s:
            self._window.popleft()
        count = len(self._window)
        if count < self.min_samples:
            self.nis = 0.0
            return self.is_slipping
        mean = sum(r for _, r in self._window) / count
        self.nis = (mean / self.window_mean_sigma) ** 2
        if not self.is_slipping:
            if self.nis > self.nis_on:
                self.is_slipping = True
                self._below_since = None
            return self.is_slipping
        if self.nis < self.nis_off:
            if self._below_since is None:
                self._below_since = stamp
            elif stamp - self._below_since >= self.hold_off_s:
                self.is_slipping = False
                self._below_since = None
        else:
            self._below_since = None
        return self.is_slipping
