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

"""Coklu teslimat gorevi (ROS'suz): durak sirasi, teslim onayi, terminal secimi.

Her durakta teslim onayi beklenir. Son onaydan sonra terminale gidilir; bir duraga
ulasilamazsa kalanlar birakilir ve dogrudan terminale donulur; terminale de gidilemezse yardim
istenir. Surusu ust katman yapar: makine komut dondurur, sonucu olayla alir.
"""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Dict, List, Optional, Tuple

from agv_manager.core.building import floor_distance
from navigation.core.map_bundle import Address

Point = Tuple[float, float]


class Phase(Enum):
    """Gorevin evresi."""

    IDLE = 'idle'
    DRIVING = 'driving'
    WAITING_CONFIRM = 'waiting_confirm'
    RETURNING = 'returning'


class Action(Enum):
    """Ust katmanin uygulayacagi komutlar."""

    DRIVE = 'drive'
    DRIVE_TERMINAL = 'drive_terminal'
    CANCEL_DRIVE = 'cancel_drive'
    HELP = 'help'


@dataclass(frozen=True)
class Command:
    """Komut ve DRIVE icin hedef adresin genel kimligi."""

    action: Action
    target: str = ''


def _nearest_first(stops: List[Address], position: Optional[Point]) -> List[Address]:
    """Duraklari en yakin komsu sirasina dizer; konum yoksa verilen ilk duraktan baslar.

    Args:
        stops: Ayni kattaki duraklar.
        position: Baslangic (x, y) [m] ya da None.

    Returns:
        Sirali duraklar.
    """
    remaining, ordered = list(stops), []
    while remaining:
        chosen = remaining[0] if position is None else min(
            remaining, key=lambda stop: math.dist(position, (stop.x_m, stop.y_m)))
        remaining.remove(chosen)
        ordered.append(chosen)
        position = (chosen.x_m, chosen.y_m)
    return ordered


def order_stops(stops: List[Address], current_floor: str, position: Optional[Point] = None,
                floor_entries: Optional[Dict[str, Point]] = None) -> List[Address]:
    """Duraklari kata gore gruplar: once bulunulan kat, sonra hep en yakin kat.

    Kat icinde en yakin durak once gelir (duz uzaklik). Tekrarlanan durak bir kez gidilir.

    Args:
        stops: Istenen duraklar, verilen sirayla.
        current_floor: Bulunulan kat.
        position: Robotun konumu.
        floor_entries: Kat -> asansorden inilen yer (x, y); verilmeyen katta ilk durak esastir.

    Returns:
        Sirali duraklar.
    """
    floors: Dict[str, List[Address]] = {}
    for stop in {stop.global_id: stop for stop in stops}.values():
        floors.setdefault(stop.floor, []).append(stop)
    ordered, floor = [], current_floor
    while floors:
        next_floor = min(floors, key=lambda item: (floor_distance(item, floor), item))
        start = position if next_floor == current_floor else (
            floor_entries or {}).get(next_floor)
        ordered.extend(_nearest_first(floors.pop(next_floor), start))
        floor = next_floor
    return ordered


def choose_terminal(addresses: List[Address], current_floor: str, position: Optional[Point],
                    home_floor: str) -> Optional[Address]:
    """Donulecek terminali secer: bu katta en yakin, yoksa ana kat, yoksa en yakin kat.

    Args:
        addresses: Butun katlarin adresleri.
        current_floor: Bulunulan kat.
        position: Robotun konumu.
        home_floor: Ana kat.

    Returns:
        Terminal; hic yoksa None.
    """
    terminals = [item for item in addresses if item.terminal]
    if not terminals:
        return None
    here = [item for item in terminals if item.floor == current_floor]
    if here:
        return _nearest_first(here, position)[0]
    home = [item for item in terminals if item.floor == home_floor]
    if home:
        return home[0]
    return min(terminals, key=lambda item: floor_distance(item.floor, current_floor))


class Mission:
    """Durak dizisini yurutur.

    Attributes:
        phase: Evre.
        stops: Sirali durak genel kimlikleri.
        index: Gidilen ya da onay beklenen durak.
        message: Son gecisin kisa aciklamasi.
    """

    def __init__(self) -> None:
        """Bos gorevle baslar."""
        self.phase = Phase.IDLE
        self.stops: List[str] = []
        self.index = 0
        self.message = ''

    @property
    def is_active(self) -> bool:
        """Gorev suruyor mu."""
        return self.phase is not Phase.IDLE

    def start(self, stops: List[str]) -> List[Command]:
        """Sirali duraklarla gorevi baslatir; gorev suruyorsa ya da liste bossa bir sey yapmaz."""
        if self.is_active or not stops:
            return []
        self.stops, self.index = list(stops), 0
        return self._drive('gorev basladi')

    def arrived(self) -> List[Command]:
        """Suren surus basariyla bitti."""
        if self.phase is Phase.DRIVING:
            self.phase = Phase.WAITING_CONFIRM
            self.message = f'teslim onayi bekleniyor: {self.stops[self.index]}'
        elif self.phase is Phase.RETURNING:
            self.phase = Phase.IDLE
            self.message = 'terminale varildi'
        return []

    def confirm(self) -> List[Command]:
        """Teslim onayi: sonraki duraga, son duraksa terminale gider."""
        if self.phase is not Phase.WAITING_CONFIRM:
            return []
        self.index += 1
        if self.index < len(self.stops):
            return self._drive('onaylandi')
        return self.go_terminal('duraklar tamam')

    def failed(self, reason: str = '') -> List[Command]:
        """Suren surus basarisiz: duraktaysa terminale doner, donusteyse yardim ister."""
        if self.phase is Phase.DRIVING:
            return self._return(f'duraga ulasilamadi ({reason}); terminale donuluyor')
        if self.phase is Phase.RETURNING:
            self.phase = Phase.IDLE
            self.message = f'terminale gidilemedi ({reason})'
            return [Command(Action.HELP)]
        return []

    def go_terminal(self, message: str = 'terminale donus istendi') -> List[Command]:
        """Kalan duraklari birakip terminale gider; gorev yokken de calisir."""
        commands = [Command(Action.CANCEL_DRIVE)] if self.phase is Phase.DRIVING else []
        return commands + self._return(message)

    def cancel(self) -> List[Command]:
        """Gorevi birakir; robot oldugu yerde kalir."""
        if not self.is_active:
            return []
        was_moving = self.phase in (Phase.DRIVING, Phase.RETURNING)
        self.phase = Phase.IDLE
        self.message = 'gorev iptal edildi'
        return [Command(Action.CANCEL_DRIVE)] if was_moving else []

    def _return(self, message: str) -> List[Command]:
        """Terminale surus komutu verir."""
        self.phase = Phase.RETURNING
        self.message = message
        return [Command(Action.DRIVE_TERMINAL)]

    def _drive(self, message: str) -> List[Command]:
        """Siradaki duraga surus komutu verir."""
        self.phase = Phase.DRIVING
        self.message = f'{message}: {self.stops[self.index]}'
        return [Command(Action.DRIVE, self.stops[self.index])]
