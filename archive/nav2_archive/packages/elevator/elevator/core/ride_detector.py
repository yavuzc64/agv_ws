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

"""Asansor yolculugu algilama (ROS'suz): IMU ivmesinden hareket basladi / bitti.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 9. D455 fabrika IMU kalibrasyonu yok (K15), bu
yuzden mutlak deger degil, hareketsizken olculen yercekimi tabanindan SAPMA kullanilir. Yalnizca
tekerlekler dururken gecerlidir. Kat sayisi (cift integral) G13 nedeniyle kullanilmaz.
"""

from enum import Enum
from typing import Tuple

Vector = Tuple[float, float, float]


class RidePhase(Enum):
    """Yolculuk asamasi."""

    STILL = 1
    MOVING = 2
    ARRIVED = 3


class RideDetector:
    """Taban ivmeden sapmaya bakarak yolculuk asamasini izler."""

    def update(self, accel_mps2: Vector, wheels_stopped: bool, stamp_s: float) -> RidePhase:
        """Bir IMU ornegini isler.

        Args:
            accel_mps2: Ivme vektoru, base_link cercevesinde.
            wheels_stopped: Tekerlek hizi sifir mi.
            stamp_s: Ornegin zamani.

        Returns:
            Guncel yolculuk asamasi.

        Raises:
            NotImplementedError: Henuz yazilmadi.
        """
        # TODO(yavuz): taban yercekimi ortalamasi, esik ve sure (asansor kaydiyla olculecek)
        # TODO(yavuz): yon (yukari/asagi) sapmanin isaretinden; IMU yoksa otomatik inis yok, HELP
        raise NotImplementedError
