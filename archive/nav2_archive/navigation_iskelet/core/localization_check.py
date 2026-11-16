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

"""Lokalizasyon dogrulama (ROS'suz): AMCL kovaryansina ek, tarama-harita eslesme olcusu.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 6.4. Filtre yanlis pozda da kendinden emin
olabilir; bu yuzden tahmin edilen pozla donusturulen lidar noktalarinin haritadaki dolu hucrelere
yakin olanlarinin orani ayrica olculur. Esik [BILINMIYOR], sahada olculecek.
"""

from enum import Enum
from typing import Sequence, Tuple

Point = Tuple[float, float]


class LocalizationVerdict(Enum):
    """Dogrulama sonucu."""

    GOOD = 1
    SUSPECT = 2
    LOST = 3


def compute_scan_match_ratio(
        scan_points_map: Sequence[Point], occupied_cells_m: Sequence[Point],
        max_distance_m: float) -> float:
    """Haritadaki dolu hucreye max_distance_m'den yakin tarama noktalarinin oranini hesaplar.

    Args:
        scan_points_map: map cercevesine donusturulmus lidar noktalari [m].
        occupied_cells_m: haritadaki dolu hucre merkezleri, map cercevesinde [m].
        max_distance_m: eslesme sayilan en buyuk mesafe.

    Returns:
        0 ile 1 arasinda oran.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): KD-agaci ya da mesafe haritasi ile hesapla; scipy bagimliligi icin once sor
    raise NotImplementedError
