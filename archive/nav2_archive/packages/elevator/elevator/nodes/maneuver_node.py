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

"""Manevra dugumu: kabine giris, ortalama, donus ve cikis; Nav2 kullanmaz.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 8. Hareket komutu ayri konuya yazilir ve
twist_mux onceligi kolun altindadir. Komut surekli yayinlanir (surucu cmd_vel_timeout 0.25 sn).
"""

from rclpy.node import Node


class ManeuverNode(Node):
    """Manevra dugumu: kabine giris, ortalama, donus ve cikis; Nav2 kullanmaz."""

    def __init__(self) -> None:
        """Dugumu olusturur."""
        super().__init__('maneuver_node')
        # TODO(yavuz): /scan, /odometry/filtered, kabin etiketi ve bolge girdileri;
        # /cmd_vel_maneuver cikisi
        # TODO(yavuz): gorev yoneticisinden gelen 'gir / don / cik' arayuzu (action; _msgs
        # paketi sorusu)
        # TODO(yavuz): bekciler: /scan, odom, IMU, kamera eskirse dur (analiz 8.5/4)
