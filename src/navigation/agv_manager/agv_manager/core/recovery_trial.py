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

"""Operatorun tetikledigi bir kurtarma denemesinin olcumu (ROS'suz).

Yontemleri karsilastirmak icindir: odometriye gore net ve en buyuk yer degistirme, donus, tekerin
aldigi yol, en yuksek teker hizi ve monitorun robotu durdurdugu sure. Teker yolu yer
degistirmeden belirgin buyukse teker bosa donmustur.
"""

import math
from typing import Optional

MAX_STEP_S = 0.5   # iki ornek arasi bundan uzunsa (veri kesintisi) yol ve sure sayilmaz


class RecoveryTrial:
    """Deneme boyunca gelen ornekleri toplar."""

    def __init__(self, action: str, start_s: float) -> None:
        """Bos bir olcum kurar.

        Args:
            action: Eylem adi (r4_rock gibi).
            start_s: Baslangic ani, tekduze saat [s].
        """
        self.action = action
        self.start_s = start_s
        self._start: Optional[tuple] = None
        self._last_s = start_s
        self._last_yaw = 0.0
        self._net_m = 0.0
        self._max_m = 0.0
        self._turned_rad = 0.0
        self._wheel_path_m = 0.0
        self._peak_mps = 0.0
        self._blocked_s = 0.0

    def add(self, now_s: float, x_m: float, y_m: float, yaw_rad: float, wheel_mps: float,
            is_blocked: bool) -> None:
        """Bir ornek ekler.

        Args:
            now_s: Tekduze saat [s].
            x_m: Odometri x [m].
            y_m: Odometri y [m].
            yaw_rad: Odometri yonu [rad].
            wheel_mps: Teker odometrisinden dogrusal hiz [m/s].
            is_blocked: Monitor robotu durduruyor.
        """
        if self._start is None:
            self._start, self._last_yaw = (x_m, y_m), yaw_rad
        step_s = now_s - self._last_s
        self._last_s = now_s
        if 0.0 < step_s <= MAX_STEP_S:
            self._wheel_path_m += abs(wheel_mps) * step_s
            if is_blocked:
                self._blocked_s += step_s
        delta = yaw_rad - self._last_yaw
        self._turned_rad += math.atan2(math.sin(delta), math.cos(delta))
        self._last_yaw = yaw_rad
        self._net_m = math.hypot(x_m - self._start[0], y_m - self._start[1])
        self._max_m = max(self._max_m, self._net_m)
        self._peak_mps = max(self._peak_mps, abs(wheel_mps))

    def summary(self, now_s: float) -> dict:
        """Olcumun ozetini dondurur.

        Args:
            now_s: Bitis ani, tekduze saat [s].

        Returns:
            JSON'a yazilabilir sozluk; has_data odometri gelip gelmedigini soyler.
        """
        return {
            'action': self.action, 'duration_s': round(now_s - self.start_s, 2),
            'has_data': self._start is not None,
            'net_m': round(self._net_m, 3), 'max_m': round(self._max_m, 3),
            'turned_deg': round(math.degrees(self._turned_rad), 1),
            'wheel_path_m': round(self._wheel_path_m, 3),
            'peak_mps': round(self._peak_mps, 3), 'blocked_s': round(self._blocked_s, 2)}


def describe(summary: dict) -> str:
    """Ozeti karar gunlugu satirina cevirir.

    Args:
        summary: RecoveryTrial.summary ciktisi.

    Returns:
        Tek satirlik metin.
    """
    if not summary['has_data']:
        return f"{summary['duration_s']:.1f} s, odometri yok"
    return (f"{summary['duration_s']:.1f} s, yer degistirme {summary['net_m']:.2f} m "
            f"(en buyuk {summary['max_m']:.2f}), donus {summary['turned_deg']:.0f} derece, "
            f"teker yolu {summary['wheel_path_m']:.2f} m, tepe hiz {summary['peak_mps']:.2f} m/s, "
            f"monitor durdurdu {summary['blocked_s']:.1f} s")
