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

"""Yolculuk durumu dugumu: D455 ivmesinden hareket basladi / bitti olaylari.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 9. odom_fusion/imu_source.py'deki base_link'e
cevirme kalibi kullanilabilir.
"""

from rclpy.node import Node


class RideStateNode(Node):
    """Yolculuk durumu dugumu: D455 ivmesinden hareket basladi / bitti olaylari."""

    def __init__(self) -> None:
        """Dugumu olusturur."""
        super().__init__('ride_state_node')
        # TODO(yavuz): /camera/camera/imu abonesi, tekerlek duruyor bilgisi,
        # /elevator/ride_state yayini
