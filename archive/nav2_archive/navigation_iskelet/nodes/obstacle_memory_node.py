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

"""Engel hafizasi dugumu: /scan ve /scan_overhang'i hafizaya isler, /nav_overlay yayinlar.

Kaynak: docs/TEK_KAT_YOL_HARITASI.md S4. Cikti nav_msgs/OccupancyGrid (harita ile ayni boyut,
orijin ve cozunurluk): 100 = engel, 0 = bos, -1 = kanit yok. Global costmap'te ikinci bir
StaticLayer bunu tuketir; AMCL yalnizca /map'i dinler, bu konuya hic bakmaz. Hafiza diske kat ve
map_id ile birlikte yazilir; map_id uyusmuyorsa yuklenmez.
"""

from rclpy.node import Node


class ObstacleMemoryNode(Node):
    """core/obstacle_memory.py'yi ROS'a baglar."""

    def __init__(self) -> None:
        """Dugumu olusturur."""
        super().__init__('obstacle_memory')
        # TODO(yavuz): /scan, /scan_overhang abonesi; TF ile harita cercevesine cevirme
        # TODO(yavuz): /nav_overlay yayincisi (transient_local, 0.2-1 Hz), diske periyodik kayit
        # TODO(yavuz): AMCL kovaryansi (/amcl_pose) ve map -> odom sicrama izleme
        # TODO(yavuz): temizleme servisi (bir bolgeyi hafizadan sil) ve oturum kimligi
