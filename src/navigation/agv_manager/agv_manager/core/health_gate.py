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

"""motion_health olcumlerinden iki karar (ROS'suz): gorev kesilsin mi, teker hizi tutulsun mu.

CUSUM alarmi fark bittikten sonra bir sure daha kalabildigi icin iki kararda da anlik artiga
bakilir. Cevre referansli artik (slip) onden yaklasan bir cisimde negatife duser; yalniz pozitif
olani (teker cevreden hizli) patinaj sayilir.
"""

from collections import deque
from dataclasses import dataclass, replace

CLASS_STALL = 1       # agv_nav_msgs/MotionHealth CLASS_* ile ayni
CLASS_SLIP_ONE = 2
CLASS_SLIP_BOTH = 4
MAX_STEP_S = 0.2      # iki ornek arasinda alarma sayilan en uzun sure


@dataclass
class HealthSample:
    """Bir motion_health mesajinin kararda kullanilan alanlari.

    Attributes:
        classification: Sinif bit maskesi.
        r_stall: Komut - teker hizi farki [m/s].
        r_yaw: Teker - jiroskop donme hizi farki [rad/s].
        r_slip: Teker - cevre hizi farki [m/s].
    """

    classification: int = 0
    r_stall: float = 0.0
    r_yaw: float = 0.0
    r_slip: float = 0.0


def is_wheel_untrusted(sample: HealthSample, linear_min: float, yaw_min: float) -> bool:
    """Su anki olcum teker odometrisinin gercek hareketi anlatmadigini mi gosteriyor.

    Args:
        sample: Son olcum.
        linear_min: Anlamli sayilan dogrusal artik [m/s].
        yaw_min: Anlamli sayilan donme artigi [rad/s].

    Returns:
        Teker ileri hizina guvenilmemeliyse True.
    """
    cls = sample.classification
    return bool((cls & CLASS_STALL and sample.r_stall > linear_min)
                or (cls & CLASS_SLIP_ONE and abs(sample.r_yaw) > yaw_min)
                or (cls & CLASS_SLIP_BOTH and sample.r_slip > linear_min))


class StuckConfirmer:
    """Takilma ya da patinaj son window_s icinde toplam confirm_s surerse bir kez onaylar.

    Kesintisizlik aranmaz: tarama olcumu bir an gecersiz kalinca sayac sifirlanmamalidir.
    """

    def __init__(self, classes: int, confirm_s: float, linear_min: float,
                 yaw_min: float, window_s: float = 1.5) -> None:
        """Onaylayiciyi kurar.

        Args:
            classes: Gorevi kesebilen sinif bitleri.
            confirm_s: Pencerede toplanmasi gereken alarm suresi [s].
            linear_min: Anlamli sayilan dogrusal artik [m/s].
            yaw_min: Anlamli sayilan donme artigi [rad/s].
            window_s: Alarm suresinin toplandigi kayan pencere [s].
        """
        self.yaw_min = yaw_min
        self.classes = classes
        self.confirm_s = confirm_s
        self.window_s = max(window_s, confirm_s)
        self.linear_min = linear_min
        self._spans = deque()
        self._last_s = None

    def step(self, now_s: float, sample: HealthSample) -> bool:
        """Yeni olcumu isler.

        Args:
            now_s: Tekduze saat [s].
            sample: Son olcum (bayatsa bos olcum verilir).

        Returns:
            Takilma bu adimda onaylandiysa True; sayac sifirlanir.
        """
        previous_s, self._last_s = self._last_s, now_s
        while self._spans and self._spans[0][0] <= now_s - self.window_s:
            self._spans.popleft()
        active = replace(sample, classification=sample.classification & self.classes)
        if not is_wheel_untrusted(active, self.linear_min, self.yaw_min):
            return False
        span_s = 0.0 if previous_s is None else min(now_s - previous_s, MAX_STEP_S)
        self._spans.append((now_s, span_s))
        if sum(span for _, span in self._spans) < self.confirm_s - 1e-6:
            return False
        self.reset()
        return True

    def reset(self) -> None:
        """Surus durdugunda toplanan sureyi sifirlar."""
        self._spans.clear()
        self._last_s = None
