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

"""Kalici engel hafizasi (ROS'suz): costmap'e giden ikinci harita, AMCL'nin /map'inden ayridir.

Amac: lidarin goremedigi (D455 ile gorulen masa kenari gibi) ve yeri degisen (saksi gibi)
engellerin sonraki kosuda da global costmap'te bulunmasi. Gozlem kaniti kaynak basina AYRI tutulur:
lidar isini masa altindan gecip D455'in isaretini silmesin. Sabit boyutludur (harita kadar), bellek
buyumez. Her hucrede kanit zamanla soner (TTL); bir hucre yeterli sayida AYRI oturumda gorulunce
engel olur. Yalnizca lokalizasyon guvenilirken (dusuk AMCL kovaryansi, kararli map -> odom)
guncellenir.
"""

from enum import Enum
from typing import Sequence, Tuple

Point = Tuple[float, float]


class EvidenceSource(Enum):
    """Gozlemin kaynagi; her kaynagin kendi kanit izgarasi vardir."""

    LIDAR = 1
    OVERHANG = 2


class EvidenceGrid:
    """Harita cercevesinde hucre basina engel kaniti, oturum sayisi ve son gorulme zamani."""

    def add_scan(self, source: EvidenceSource, sensor_xy_map: Point,
                 hits_map: Sequence[Point], stamp_s: float, session_id: int) -> None:
        """Bir taramanin bitis noktalarini engel, isin boyunu bos kaniti olarak isler.

        Args:
            source: Gozlemin kaynagi.
            sensor_xy_map: Sensorun harita cercevesindeki konumu [m].
            hits_map: Isin bitis noktalari, harita cercevesinde [m].
            stamp_s: Taramanin zamani [s].
            session_id: Calisma oturumu (ayni engel tek oturumda kalici sayilmaz).

        Raises:
            NotImplementedError: Henuz yazilmadi.
        """
        # TODO(yavuz): numpy ile vektorel isin gezdirme; lidar isinlari seyreltilir, 5 Hz sinir
        raise NotImplementedError

    def decay(self, now_s: float) -> None:
        """Kaniti TTL'e gore soldurur.

        Args:
            now_s: Simdiki zaman [s].

        Raises:
            NotImplementedError: Henuz yazilmadi.
        """
        raise NotImplementedError


def can_update_overlay(amcl_covariance_ok: bool, map_to_odom_stable: bool) -> bool:
    """Lokalizasyon guvenilir degilse hafizaya yazmaz (yanlis poz hafizayi bozar).

    Args:
        amcl_covariance_ok: AMCL kovaryansi esigin altinda mi.
        map_to_odom_stable: map -> odom son pencerede sicramadi mi.

    Returns:
        Guncelleme yapilabilirse True.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): esikler parametre; tarama-harita eslesme olcusu da eklenecek
    # (core/localization_check.py)
    raise NotImplementedError
