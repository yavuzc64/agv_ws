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

"""Harita revizyonu (ROS'suz, cevrimdisi): AMCL haritasini kontrollu sekilde guncelleme onerisi.

AMCL haritasi calisma aninda DEGISMEZ. Degisiklik oturumlar arasinda, yalnizca lidar
kanitindan (D455 degil) uretilen bir ADAY haritayla yapilir: ayni orijin, boyut ve cozunurluk
(waypoint'ler gecerli kalir), yalnizca piksel icerigi degisir. Aday, kayitli bag'lerde eski ve
yeni haritayla AMCL calistirilarak karsilastirilir; kotulesme yoksa ve operator onaylarsa yeni
revizyon olur. Hareketli nesneler (insan, arac, kapi durumu) haritaya girmemeli: yalnizca cok
oturumda tutarli hucreler.
"""

from typing import Sequence


def propose_map_revision(map_yaml_path: str, bag_paths: Sequence[str],
                         min_sessions: int) -> str:
    """Kayitli lidar oturumlarindan aday harita uretir.

    Args:
        map_yaml_path: Mevcut harita yaml'i.
        bag_paths: Lidar + odom + TF iceren oturum kayitlari.
        min_sessions: Bir hucre degisikliginin kabul edilmesi icin gereken ayri oturum sayisi.

    Returns:
        Aday haritanin yaml yolu.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): once harita kazimi (eski engel kalkti, yeni sabit engel geldi), sonra
    # dogrulama: eski ve yeni haritayla AMCL tekrar oynatimi, scan-match ve map -> odom sicrama
    # karsilastirmasi
    raise NotImplementedError
