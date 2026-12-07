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

"""Yerinde donuste teker patinaji tespiti (ROS'suz).

Tekerler donerken jiroskop donmuyorsa robot yerinde saymaktadir. Aci farki kisa bir pencerede
toplanir ve kosul kesintisiz hold_s surerse patinaj bildirilir.
"""

from collections import deque

MAX_SAMPLE_GAP_S = 0.5
"""Ornekler arasi bundan uzun bosluk varsa pencere bastan toplanir [s]."""


class PivotSlipDetector:
    """Teker ve jiroskop donus acilarini karsilastirir.

    Attributes:
        wheel_rad: Son penceredeki teker donusu [rad].
        gyro_rad: Son penceredeki jiroskop donusu [rad].
    """

    def __init__(self, ratio: float, window_s: float, hold_s: float, min_turn_rad: float,
                 max_linear_mps: float) -> None:
        """Esikleri saklar.

        Args:
            ratio: Jiroskop / teker donusu bunun altindaysa patinaj.
            window_s: Acilarin toplandigi pencere [s].
            hold_s: Kosulun kesintisiz surmesi gereken sure [s]; 0 = kapali.
            min_turn_rad: Penceredeki teker donusu bundan azsa karar verilmez [rad].
            max_linear_mps: Teker ileri hizi bunu asarsa yerinde donus degildir [m/s].
        """
        self._ratio = ratio
        self._window_s = window_s
        self._hold_s = hold_s
        self._min_turn_rad = min_turn_rad
        self._max_linear_mps = max_linear_mps
        self._samples: deque = deque()
        self._last_s = float('-inf')
        self._since_s = None
        self._is_window_full = False
        self.wheel_rad = 0.0
        self.gyro_rad = 0.0

    def reset(self) -> None:
        """Pencereyi ve sureyi sifirlar."""
        self._samples.clear()
        self._since_s = None
        self._is_window_full = False
        self._last_s = float('-inf')

    def step(self, now_s: float, linear_mps: float, wheel_rad_s: float,
             gyro_rad_s: float) -> bool:
        """Yeni ornegi ekler.

        Args:
            now_s: Tekduze saat [s].
            linear_mps: Teker ileri hizi [m/s].
            wheel_rad_s: Teker donme hizi [rad/s].
            gyro_rad_s: Jiroskop donme hizi [rad/s].

        Returns:
            Patinaj onaylandiysa True (bir kez; sonra bastan sayilir).
        """
        if self._hold_s <= 0.0:
            return False
        dt_s = now_s - self._last_s
        if dt_s > MAX_SAMPLE_GAP_S or abs(linear_mps) > self._max_linear_mps:
            self.reset()
            self._last_s = now_s
            return False
        self._last_s = now_s
        self._samples.append((now_s, wheel_rad_s * dt_s, gyro_rad_s * dt_s))
        while now_s - self._samples[0][0] >= self._window_s:
            self._samples.popleft()
            self._is_window_full = True
        self.wheel_rad = sum(sample[1] for sample in self._samples)
        self.gyro_rad = sum(sample[2] for sample in self._samples)
        is_slipping = (self._is_window_full and abs(self.wheel_rad) >= self._min_turn_rad
                       and abs(self.gyro_rad) < self._ratio * abs(self.wheel_rad))
        if not is_slipping:
            self._since_s = None
            return False
        if self._since_s is None:
            self._since_s = now_s
        if now_s - self._since_s < self._hold_s:
            return False
        self.reset()
        return True
