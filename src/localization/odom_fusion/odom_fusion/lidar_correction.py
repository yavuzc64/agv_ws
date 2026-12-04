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

"""Teker ileri hizini lidarla olculen patinaja gore duzelten ROS'suz hesap.

agv_motion_health tarama karsilastirmasindan r_slip yayinlar: teker hizinin, taramanin gosterdigi
hizi asan kismi (teker yonunde pozitif). Surekli karistirmak lidar gurultusunu biriktirir; bu
yuzden duzeltme yalnizca fark esigi asinca uygulanir (F0 kapanis testi, 2026-12-04).
"""

import math


class LidarSlipCorrection:
    """Son lidar patinaj olcumunu tutar ve teker hizina uygular."""

    def __init__(self, min_slip_mps: float, max_age_s: float, min_wheel_mps: float) -> None:
        """Esikleri alir.

        Args:
            min_slip_mps: Duzeltme icin gereken en kucuk mutlak patinaj [m/s].
            max_age_s: Olcum bundan eskiyse kullanilmaz [s].
            min_wheel_mps: Teker bundan yavassa yon belirsizdir, duzeltilmez [m/s].
        """
        self.min_slip_mps = min_slip_mps
        self.max_age_s = max_age_s
        self.min_wheel_mps = min_wheel_mps
        self._stamp_s = -math.inf
        self._slip_mps = 0.0
        self._is_valid = False

    def update(self, stamp_s: float, slip_mps: float, is_valid: bool) -> None:
        """Yeni olcumu saklar."""
        self._stamp_s = stamp_s
        self._slip_mps = slip_mps
        self._is_valid = is_valid

    def apply(self, stamp_s: float, wheel_mps: float) -> float:
        """Duzeltilmis ileri hizi dondurur; kosullar saglanmiyorsa teker hizini aynen."""
        if (not self._is_valid or abs(stamp_s - self._stamp_s) > self.max_age_s
                or abs(self._slip_mps) <= self.min_slip_mps
                or abs(wheel_mps) < self.min_wheel_mps):
            return wheel_mps
        return wheel_mps - math.copysign(1.0, wheel_mps) * self._slip_mps
