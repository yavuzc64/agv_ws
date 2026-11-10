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

"""Kat yoneticisi dugumu: kat degisiminde map_server, costmap ve AMCL'yi sirayla yonetir.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 6.3 ve 6.5. Adim sirasi
core/floor_switch.py'dedir.
Gorev yoneticisi (mission_manager) bu dugume "su kata gec" der; sonuc kodu basarisizsa robot INMEZ.
"""

from rclpy.node import Node


class FloorManager(Node):
    """Kat haritasi yukleme, costmap temizligi ve baslangic pozu verme isini yurutur."""

    def __init__(self) -> None:
        """Dugumu olusturur."""
        super().__init__('floor_manager')
        # TODO(yavuz): /map_server/load_map istemcisi, costmap temizleme istemcileri,
        # /initialpose yayincisi
        # TODO(yavuz): son kat ve son pozu diske kalici yaz, acilista oku (analiz 6.5)
        # TODO(yavuz): arayuz: kat degistir servisi/action'i; mesaj tipi icin once sor
        # (CONVENTIONS 1.3)
