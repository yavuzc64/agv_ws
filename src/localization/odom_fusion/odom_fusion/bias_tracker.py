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

"""Duragan jiroskop bias izleyici (saf mantik, ROS yok).

Arac duruyorken jiroskobun yaw hizi okumasi gercekte sifirdir; okunan deger bias'tir. Izleyici bu
degeri yavas bir ortalamayla gunceller. Bias sicaklikla kaydigi icin sabit bir deger yetmez.
Hareket, durduktan sonraki oturma payi ve jiroskobun bias'tan beklenmedik sapmasi (arac elle
itilmis olabilir) guncellemeyi durdurur.
"""

MAX_STEP_S = 0.1
"""Iki ornek arasi bundan buyukse akis kesilmis sayilir ve oturma payi bastan baslar [s]."""


class StationaryBiasTracker:
    """Duragan donemlerde yaw hizi bias'ini ortalayan izleyici."""

    def __init__(self, initial_bias: float, prior_s: float, time_constant_s: float,
                 hold_s: float, max_deviation: float) -> None:
        """Izleyiciyi kurar.

        Args:
            initial_bias: Baslangic bias'i [rad/s]; onceki olcumden.
            prior_s: Baslangic degerinin agirligi, duragan sure olarak [s].
            time_constant_s: Uzun sureli ortalamanin zaman sabiti [s].
            hold_s: Durduktan sonra guncellemeden once beklenecek sure [s].
            max_deviation: Okuma bias'tan bu kadar saparsa guncellenmez [rad/s].

        Raises:
            ValueError: Sure parametrelerinden biri sifir ya da negatifse.
        """
        if prior_s <= 0.0 or time_constant_s <= 0.0 or hold_s < 0.0 or max_deviation <= 0.0:
            raise ValueError('prior_s, time_constant_s and max_deviation must be > 0, hold_s >= 0')
        self.bias = initial_bias
        self.time_constant_s = time_constant_s
        self.hold_s = hold_s
        self.max_deviation = max_deviation
        self.is_updating = False
        self._weight_s = min(prior_s, time_constant_s)
        self._still_since = None
        self._last_stamp = None

    def update(self, stamp: float, rate: float, is_still: bool) -> float:
        """Bir olcumle bias'i gunceller.

        Args:
            stamp: Olcum zamani [s].
            rate: Ham (bias cikarilmamis) yaw hizi [rad/s].
            is_still: Tekerlek odometrisine gore arac duruyor mu.

        Returns:
            Guncel bias [rad/s].
        """
        self.is_updating = False
        previous = self._last_stamp
        self._last_stamp = stamp
        if not is_still or previous is None or stamp - previous > MAX_STEP_S:
            self._still_since = stamp if is_still else None
            return self.bias
        if self._still_since is None:
            self._still_since = stamp
        if stamp - self._still_since < self.hold_s:
            return self.bias
        if abs(rate - self.bias) > self.max_deviation:
            self._still_since = None
            return self.bias
        # Ortalama agirligi duragan sure kadar buyur ve zaman sabitinde sinirlanir: ilk
        # saniyelerde hizli yakinsar, sonra ustel ortalamaya donusur.
        step = stamp - previous
        self._weight_s = min(self._weight_s + step, self.time_constant_s)
        self.bias += step / self._weight_s * (rate - self.bias)
        self.is_updating = True
        return self.bias
