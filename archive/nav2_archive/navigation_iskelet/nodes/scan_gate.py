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

"""Tarama kapisi: kabin icindeyken AMCL'ye giden /scan'i keser.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 6.3 adim 1. Kabin ici haritada yok; robot
kabinde donerken AMCL eslesmeyen taramalarla bozulmasin diye AMCL /scan yerine bu dugumun
cikisini dinler.
"""

from rclpy.node import Node


class ScanGate(Node):
    """/scan'i acik ise ileten, kapali ise tutan dugum."""

    def __init__(self) -> None:
        """Dugumu olusturur."""
        super().__init__('scan_gate')
        # TODO(yavuz): /scan abonesi, /scan_gated yayincisi, ac/kapa servisi (std_srvs/SetBool)
        # TODO(yavuz): amcl.scan_topic'i /scan_gated yap (config/nav2_params.yaml)
