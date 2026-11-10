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

"""Kalici gorev durumu (ROS'suz): dugum ya da robot yeniden acilinca devam etmek icin.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 7.4/5 ve 6.5. Her gecista yazilir; okunan durum
sensorle dogrulanir ve robot PAUSED'da acilir, kendiliginden harekete gecmez.
"""

from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class MissionSnapshot:
    """Diske yazilan durum: gorev, durum, bolge, kat ve son iyi poz."""

    mission_id: Optional[str]
    state: str
    zone: str
    current_floor: Optional[str]
    last_good_pose: Optional[Tuple[float, float, float]]


def save_snapshot(path: str, snapshot: MissionSnapshot) -> None:
    """Durumu atomik olarak diske yazar.

    Args:
        path: Hedef dosya.
        snapshot: Yazilacak durum.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): gecici dosyaya yaz, sonra rename (yarim yazilmis dosya kalmasin)
    raise NotImplementedError


def load_snapshot(path: str) -> Optional[MissionSnapshot]:
    """Son yazilan durumu okur.

    Args:
        path: Okunacak dosya.

    Returns:
        Durum; dosya yoksa ya da bozuksa None.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    raise NotImplementedError
