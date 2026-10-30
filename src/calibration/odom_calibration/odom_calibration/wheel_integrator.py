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

"""Tekerlek acilarindan aday geometriyle odometriyi yeniden hesaplar (saf mantik, ROS yok).

Surucunun /joint_states konumlari yaricap ve iz genisliginden bagimsizdir (yalnizca dislli
orani ve enkoder cozunurlugune baglidir). Bu yuzden ayni acilardan farkli bir sol/sag yaricap
ve iz genisligiyle poz yeniden hesaplanabilir. Yay modeli roboteq_driver/diff_drive.hpp'deki
Odometry::update ile aynidir.
"""

from collections import deque
import math
from typing import Deque, Tuple


class WheelIntegrator:
    """Sol/sag tekerlek acilarindan poz ve hiz uretir; geometri calisirken degistirilebilir."""

    def __init__(self, radius_left: float, radius_right: float, track_width: float,
                 twist_window: float = 0.05) -> None:
        """Geometriyi ve hiz penceresini ayarlar.

        Args:
            radius_left: Sol tekerlek yaricapi [m].
            radius_right: Sag tekerlek yaricapi [m].
            track_width: Tekerlek orta noktalari arasi mesafe [m].
            twist_window: Hizin ortalamasinin alindigi en kisa sure [s]; 0 ise ham hiz.
        """
        self.radius_left = radius_left
        self.radius_right = radius_right
        self.track_width = track_width
        self.twist_window = twist_window
        self.reset()

    def reset(self) -> None:
        """Pozu sifirlar; sonraki ornek yeni aci tabani olur."""
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self.stamp = 0.0
        self.updates = 0
        self._path = 0.0
        self._heading = 0.0
        self._prev = None
        self._hist: Deque[Tuple[float, float, float]] = deque()

    def update(self, stamp: float, left_rad: float, right_rad: float) -> bool:
        """Yeni bir aci ornegiyle pozu ilerletir.

        Args:
            stamp: Ornegin zaman damgasi [s].
            left_rad: Sol tekerlegin birikmis acisi [rad].
            right_rad: Sag tekerlegin birikmis acisi [rad].

        Returns:
            Poz ilerlediyse True; ilk ornek ya da ilerlemeyen damga icin False.
        """
        if self._prev is None:
            self._prev = (stamp, left_rad, right_rad)
            self.stamp = stamp
            self._hist = deque([(stamp, 0.0, 0.0)])
            return False
        prev_stamp, prev_left, prev_right = self._prev
        if stamp <= prev_stamp:
            return False
        self._prev = (stamp, left_rad, right_rad)
        dl = self.radius_left * (left_rad - prev_left)
        dr = self.radius_right * (right_rad - prev_right)
        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.track_width
        self._advance_pose(ds, dth)
        self._path += ds
        self._heading += dth
        self.stamp = stamp
        self.updates += 1
        self._update_twist(stamp)
        return True

    def _advance_pose(self, ds: float, dth: float) -> None:
        """Pozu bir adim sabit egrilikli yay boyunca ilerletir."""
        th = self.yaw
        if abs(dth) > 1e-6:
            # Sabit egrilikte teget integrali: yaricap ds/dth, konum farki yayin kirisi.
            r = ds / dth
            self.x += r * (math.sin(th + dth) - math.sin(th))
            self.y -= r * (math.cos(th + dth) - math.cos(th))
        else:
            # Donus ihmal edilebilirse orta aciyla duz gidis (yayin sinir hali).
            self.x += ds * math.cos(th + dth / 2.0)
            self.y += ds * math.sin(th + dth / 2.0)
        self.yaw = math.remainder(th + dth, 2.0 * math.pi)

    def _update_twist(self, stamp: float) -> None:
        """Hizi, en az twist_window eski en yeni kayitla simdiki deger arasindan hesaplar."""
        self._hist.append((stamp, self._path, self._heading))
        while len(self._hist) > 2 and stamp - self._hist[1][0] >= self.twist_window:
            self._hist.popleft()
        ref = self._hist[0] if self.twist_window > 0.0 else self._hist[-2]
        span = stamp - ref[0]
        self.v = (self._path - ref[1]) / span
        self.w = (self._heading - ref[2]) / span
        while len(self._hist) > 64:
            self._hist.popleft()

    @property
    def heading_unwrapped(self) -> float:
        """Sarilmamis birikmis yon [rad]; cok turlu donuslerde yaw'in aksine artmaya devam eder."""
        return self._heading
