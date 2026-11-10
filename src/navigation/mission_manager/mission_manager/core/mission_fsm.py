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

"""Gorev seviyesi durum makinesi (ROS'suz).

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 7.2 ve 7.4. Gecis tablosu veri olarak
tutulur, her gecis birim testlenebilir olmalidir. Tanimsiz olay yok sayilir ve loglanir.
"""

from enum import Enum
from typing import Optional


class MissionState(Enum):
    """Gorev seviyesi durumlari; son dortu her durumdan girilebilen global durumlardir."""

    IDLE = 1
    PLAN = 2
    NAVIGATE = 3
    ELEVATOR_TRANSFER = 4
    DELIVER = 5
    HELP = 6
    PAUSED = 7
    MANUAL = 8
    FAULT = 9


class HumanEvent(Enum):
    """Operatorun ya da asansor yardimcisinin gonderdigi olaylar."""

    HELPER_ACK = 1
    ENTER = 2
    ITEM_TAKEN = 3
    RESUME = 4
    ABORT = 5
    CONFIRM_POSE = 6


class MissionFsm:
    """Gorev durum makinesi; olay alir, gecis nedeniyle birlikte yeni durumu dondurur."""

    def __init__(self) -> None:
        """Makineyi IDLE durumunda baslatir."""
        self.state = MissionState.IDLE

    def handle_human_event(self, event: HumanEvent) -> Optional[MissionState]:
        """Insan olayini isler.

        Args:
            event: Gelen olay.

        Returns:
            Gecis olduysa yeni durum, yoksa None.

        Raises:
            NotImplementedError: Henuz yazilmadi.
        """
        # TODO(yavuz): gecis tablosu (veri olarak), her bekleme durumu icin zaman asimi -> HELP
        # TODO(yavuz): Nav2 sonucu, asansor alt makinesi sonucu ve surucu durumu olaylari
        raise NotImplementedError
