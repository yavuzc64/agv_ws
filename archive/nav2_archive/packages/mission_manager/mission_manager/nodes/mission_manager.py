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

"""Gorev yoneticisi dugumu: core/mission_fsm.py'yi ROS'a baglar.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 3 ve 7. Nav2 hazir degilken hedef gondermez;
manevraya gecmeden once Nav2 hedefini iptal eder. Durum /mission/state konusunda yayinlanir.
"""

from rclpy.node import Node


class MissionManager(Node):
    """Gorev komutunu alir, Nav2 ve elevator dugumlerine bacaklari dagitir."""

    def __init__(self) -> None:
        """Dugumu olusturur."""
        super().__init__('mission_manager')
        # TODO(yavuz): navigation/NavigateToPose action istemcisi (nav2_msgs bagimliligi eklenecek)
        # TODO(yavuz): /mission/state yayini ve olay logu (JSONL, analiz 13.1)
        # TODO(yavuz): arayuz (gorev istegi, insan olaylari): standart mesaj mi, ozel _msgs
        # paketi mi, once sor
