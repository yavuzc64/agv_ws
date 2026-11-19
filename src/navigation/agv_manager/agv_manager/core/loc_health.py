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

"""Surus sirasinda lokalizasyon sagligi (ROS'suz): taramanin haritaya uyum oraninin histerezisi.

Oran her olcumde map -> base_link pozunda hesaplanir (scan_match). AMCL kovaryansi donuslerde
kucuk kalip poz yine de kayabildigi icin karar orana dayanir. Gecici dusus (gecen insan) kayip
sayilmaz: oran lost_after_s boyunca lost_ratio altinda kalmalidir. Kayiptan cikmak icin oran
ok_after_s boyunca ok_ratio ustunde kalmalidir.
"""

from dataclasses import dataclass
from enum import IntEnum
from typing import Optional


class LocState(IntEnum):
    """Lokalizasyon sagligi."""

    UNKNOWN = 0    # olcum yok (harita, tarama ya da TF eksik)
    OK = 1
    DEGRADED = 2   # oran esikler arasinda; bilgi icin
    LOST = 3


@dataclass
class LocHealthConfig:
    """Esikler ve sureler.

    Attributes:
        lost_ratio: Bunun altindaki oran kayip belirtisidir.
        ok_ratio: Bunun ustundeki oran saglikli belirtisidir.
        lost_after_s: Oran bu kadar lost_ratio altinda kalirsa LOST [s].
        ok_after_s: Oran bu kadar ok_ratio ustunde kalirsa OK [s].
        max_age_s: Bu kadar olcum gelmezse durum UNKNOWN olur [s].
    """

    lost_ratio: float = 0.25
    ok_ratio: float = 0.45
    lost_after_s: float = 3.0
    ok_after_s: float = 1.0
    max_age_s: float = 2.0


class LocHealth:
    """Uyum oranindan histerezisli lokalizasyon sagligi cikarir.

    Attributes:
        config: Ayarlar.
        state: Gecerli durum.
        ratio: Son olculen oran; olcum yoksa None.
    """

    def __init__(self, config: LocHealthConfig) -> None:
        """Izleyiciyi UNKNOWN durumunda kurar.

        Args:
            config: Ayarlar.
        """
        self.config = config
        self.state = LocState.UNKNOWN
        self.ratio: Optional[float] = None
        self._measured_s = float('-inf')
        self._low_since_s = float('inf')
        self._high_since_s = float('inf')

    def update(self, now_s: float, ratio: Optional[float]) -> LocState:
        """Yeni olcumu (ya da olcum yoklugunu) isler.

        Args:
            now_s: Tekduze saat [s].
            ratio: Uyum orani (0..1); olculemediyse None.

        Returns:
            Gecerli durum.
        """
        if ratio is None:
            if now_s - self._measured_s > self.config.max_age_s:
                self.ratio = None
                self.state = LocState.UNKNOWN
            return self.state
        self.ratio = ratio
        self._measured_s = now_s
        is_low = ratio < self.config.lost_ratio
        is_high = ratio >= self.config.ok_ratio
        self._low_since_s = min(self._low_since_s, now_s) if is_low else float('inf')
        self._high_since_s = min(self._high_since_s, now_s) if is_high else float('inf')
        if now_s - self._low_since_s >= self.config.lost_after_s:
            self.state = LocState.LOST
        elif now_s - self._high_since_s >= self.config.ok_after_s:
            self.state = LocState.OK
        elif not is_high and self.state is LocState.OK:
            self.state = LocState.DEGRADED
        return self.state
