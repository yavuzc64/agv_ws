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

"""Kat degisim sirasi (ROS'suz): hangi adimin hangi sirayla ve hangi sonuc koduyla yapilacagi.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 6.3. Sira onemlidir: baslangic pozu yeni
harita AMCL'ye ULASTIKTAN sonra verilmezse poz eski haritaya uygulanir. Servis cagrilari
nodes/floor_manager.py'dedir.
"""

from enum import Enum
from typing import List


class FloorSwitchStep(Enum):
    """Kat degisiminin adimlari, uygulanma sirasiyla."""

    CLOSE_SCAN_GATE = 1
    LOAD_MAP = 2
    CLEAR_COSTMAPS = 3
    SET_INITIAL_POSE = 4
    OPEN_SCAN_GATE = 5
    VERIFY_LOCALIZATION = 6


def plan_floor_switch(has_initial_pose: bool) -> List[FloorSwitchStep]:
    """Kat degisimi icin adim listesini cikarir.

    Args:
        has_initial_pose: Kabine gore korunan pozdan baslangic pozu hesaplanabildi mi.

    Returns:
        Sirali adim listesi.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): poz yoksa SET_INITIAL_POSE yerine operatorden poz isteme dalini ekle
    raise NotImplementedError
