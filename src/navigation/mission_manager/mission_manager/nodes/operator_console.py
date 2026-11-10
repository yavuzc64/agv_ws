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

"""Operator konsolu: SSH + tmux ile kullanilan terminal arayuzu.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 14. Tablet gelince ayni gorev ve insan olayi
arayuzu kullanilir, yalnizca istemci degisir.
"""

from rclpy.node import Node


class OperatorConsole(Node):
    """Gorev girer, insan olaylarini gonderir, durumu gosterir."""

    def __init__(self) -> None:
        """Dugumu olusturur."""
        super().__init__('operator_console')
        # TODO(yavuz): komutlar: go <adres>, ack, enter, resume, abort, mark <isim> (analiz 5.2/2)
        # TODO(yavuz): durum yayinini gosteren terminal ekrani
