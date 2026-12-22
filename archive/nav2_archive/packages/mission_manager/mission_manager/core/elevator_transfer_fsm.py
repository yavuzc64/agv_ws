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

"""Asansor alt makinesi (ROS'suz): gorev yoneticisinin asansor asamasini yurutme sirasi.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 7.3 (E0-E14). Bu makine SIRAYI yonetir:
lobiye git, yardim iste, kapi kaniti bekle, manevrayi baslat, kat haritasini degistir.
Manevranin kendisi (E6, E7, E13) ve algi elevator paketindedir.
"""

from enum import Enum


class ElevatorTransferState(Enum):
    """Asansor alt makinesinin durumlari (E0-E14)."""

    GO_TO_LOBBY = 0
    REQUEST_HELP = 1
    WAIT_HELPER_ACK = 2
    WAIT_ENTER_CMD = 3
    VERIFY_DOOR_OPEN = 4
    CHECK_CABIN_EMPTY = 5
    ENTER = 6
    CENTER_AND_TURN = 7
    SIGNAL_BOARDED = 8
    WAIT_DOOR_CLOSED = 9
    RIDE = 10
    WAIT_DOOR_OPEN = 11
    SWITCH_MAP = 12
    EXIT = 13
    RELOCALIZE = 14


class ElevatorTransferFsm:
    """Asansor alt makinesi."""

    def __init__(self) -> None:
        """Makineyi GO_TO_LOBBY durumunda baslatir."""
        self.state = ElevatorTransferState.GO_TO_LOBBY

    def step(self) -> ElevatorTransferState:
        """Mevcut kanita gore bir sonraki duruma gecer.

        Returns:
            Gecis sonrasi durum.

        Raises:
            NotImplementedError: Henuz yazilmadi.
        """
        # TODO(yavuz): ENTER/CENTER_AND_TURN/EXIT taahhut durumlari: iptal guvenli bolgeye
        # kadar ertelenir
        # TODO(yavuz): inme kurali: hareket olmadan kapi acilirsa WAIT_DOOR_CLOSED'a don
        # (analiz 15/10)
        # TODO(yavuz): SWITCH_MAP basarisizsa robot inmez, HELP (analiz 15/15)
        raise NotImplementedError
