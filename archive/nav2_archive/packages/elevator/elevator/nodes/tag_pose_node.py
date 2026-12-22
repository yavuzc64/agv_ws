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

"""AprilTag poz dugumu: kabin ve lobi etiketlerinden poz kestirimi.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 5.3 ve 8.2. apriltag_ros apt paketi gerekir
(Jazzy adi dogrulanacak); kurulum kullanicidadir.
"""

from rclpy.node import Node


class TagPoseNode(Node):
    """AprilTag poz dugumu: kabin ve lobi etiketlerinden poz kestirimi."""

    def __init__(self) -> None:
        """Dugumu olusturur."""
        super().__init__('tag_pose_node')
        # TODO(yavuz): etiket ailesi ve boyutu [BILINMIYOR], test edilecek
        # TODO(yavuz): kabin etiketleri kabin cercevesinde, lobi etiketleri harita cercevesinde
