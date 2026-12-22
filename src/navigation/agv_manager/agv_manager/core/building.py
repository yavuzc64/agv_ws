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

"""Bina modeli (ROS'suz): kat -> harita paketi, asansor katalogu ve katlar arasi adres cozumu.

Model yalniz yuklemede kurulur; sorgular bellektedir. Kaynak dosyalar maps/nav altindadir
(bicim: navigation/docs/HARITA_YAYINLAMA.md).
"""

from dataclasses import dataclass, field, replace
from typing import Dict, List, Optional

from navigation.core.map_bundle import (
    Address, BundleError, Elevator, find_address, is_terminal, load_building_config, load_bundle,
    MapBundle)

DEFAULT_PRIORITY = 0
# TAHMIN: kapi onayi bu surede gelmezse diger asansor denenir.
DEFAULT_DOOR_WAIT_TIMEOUT_S = 120.0


@dataclass(frozen=True)
class ElevatorSettings:
    """Katalogdaki asansor ayari.

    Attributes:
        priority: Buyuk olan once secilir.
        enabled: False ise hic secilmez.
        door_wait_timeout_s: Kapi onayi icin bekleme siniri [s].
    """

    priority: int = DEFAULT_PRIORITY
    enabled: bool = True
    door_wait_timeout_s: float = DEFAULT_DOOR_WAIT_TIMEOUT_S


@dataclass
class Building:
    """Yuklu bina.

    Attributes:
        floors: Kat -> o katin harita paketi.
        catalog: Asansor kimligi -> ayar.
        home_floor: Bulunulan katta terminal yoksa donulen kat.
        errors: Yuklenemeyen paketlerin ve ayar hatalarinin aciklamalari.
    """

    floors: Dict[str, MapBundle] = field(default_factory=dict)
    catalog: Dict[str, ElevatorSettings] = field(default_factory=dict)
    errors: List[str] = field(default_factory=list)
    home_floor: str = ''

    def settings(self, elevator_id: str) -> ElevatorSettings:
        """Asansorun ayarini verir; katalogda yoksa varsayilani."""
        return self.catalog.get(elevator_id, ElevatorSettings())

    def elevator(self, floor: str, elevator_id: str) -> Optional[Elevator]:
        """Katta bu kimlikli asansoru verir; kat ya da asansor yoksa None."""
        bundle = self.floors.get(floor)
        if bundle is None:
            return None
        return next((item for item in bundle.elevators if item.elevator_id == elevator_id), None)

    def addresses(self) -> List[Address]:
        """Butun katlarin adreslerini kat sirasiyla verir."""
        return [address for floor in sorted(self.floors, key=floor_number)
                for address in self.floors[floor].addresses]

    def find_address(self, query: str, current_floor: str) -> Optional[Address]:
        """Adresi cozer: once bulunulan katta, sonra diger katlarda.

        Args:
            query: Kimlik, <map_id>/<kimlik> ya da oda numarasi.
            current_floor: Bulunulan kat.

        Returns:
            Adres; yoksa None.
        """
        order = sorted(self.floors, key=lambda floor: floor_distance(floor, current_floor))
        for floor in order:
            found = find_address(self.floors[floor].addresses, query)
            if found is not None:
                return found
        return None


def floor_number(floor: str) -> int:
    """Kat metnini sayiya cevirir; sayi degilse 0."""
    try:
        return int(floor)
    except ValueError:
        return 0


def floor_distance(first: str, second: str) -> int:
    """Iki kat arasindaki kat farkini verir."""
    return abs(floor_number(first) - floor_number(second))


def parse_settings(entry: dict) -> ElevatorSettings:
    """Katalog kaydini ayara cevirir; eksik alan varsayilan olur.

    Args:
        entry: building.yaml asansor kaydi.

    Returns:
        Ayar.
    """
    return ElevatorSettings(
        priority=int(entry.get('priority', DEFAULT_PRIORITY)),
        enabled=bool(entry.get('enabled', True)),
        door_wait_timeout_s=float(
            entry.get('door_wait_timeout_s', DEFAULT_DOOR_WAIT_TIMEOUT_S)))


def load(maps_root: str) -> Building:
    """building.yaml'daki paketleri ve ayarlari yukler; bozuk paket atlanip errors'a yazilir.

    Args:
        maps_root: Paket koku (maps/nav).

    Returns:
        Bina; adreslerin terminal alani building.yaml'dan gelir.
    """
    try:
        config = load_building_config(maps_root)
    except BundleError as error:
        return Building(errors=[str(error)])
    building = Building(home_floor=config['home_floor'], catalog={
        key: parse_settings(value) for key, value in config['elevators'].items()})
    for floor, entry in config['floors'].items():
        map_id, terminals = entry['map_id'], entry['terminals']
        if not map_id:
            continue
        try:
            bundle = load_bundle(maps_root, map_id)
        except (BundleError, OSError, KeyError, TypeError, ValueError) as error:
            building.errors.append(f'kat {floor} ({map_id}): {error}')
            continue
        building.errors.extend(
            f"kat {floor}: terminal '{name}' adreslerde yok" for name in terminals
            if not any(is_terminal(address, [name]) for address in bundle.addresses))
        bundle.addresses = [replace(address, terminal=is_terminal(address, terminals))
                            for address in bundle.addresses]
        building.floors[floor] = bundle
    return building
