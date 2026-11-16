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

"""Yerel hafiza izgarasi (ROS'suz): odom cercevesinde biriken kucuk dolu/bos izgara.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 8.2. Arka taraf kor oldugu icin donuste ve
geri itmede (G10) arkanin son goruldugu hali buradan alinir.
"""

from typing import Sequence, Tuple

Point = Tuple[float, float]


class LocalGrid:
    """Robot cevresinde odom cercevesinde biriktirilen izgara."""

    def add_scan(self, points_odom: Sequence[Point]) -> None:
        """Bir taramanin odom cercevesindeki noktalarini izgaraya isler.

        Args:
            points_odom: Tarama noktalari [m].

        Raises:
            NotImplementedError: Henuz yazilmadi.
        """
        raise NotImplementedError

    def is_area_free(self, area_odom: Sequence[Point]) -> bool:
        """Verilen poligon izgarada bos gorunuyor mu.

        Args:
            area_odom: Poligon koseleri, odom cercevesinde.

        Returns:
            Bos ise True; bilinmeyen hucre varsa False.

        Raises:
            NotImplementedError: Henuz yazilmadi.
        """
        raise NotImplementedError
