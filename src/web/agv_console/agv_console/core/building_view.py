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


"""Binanin konsol gorunumu (ROS'suz): katlarin adresleri ve asansorlerin gittigi katlar."""

from navigation.core.map_bundle import (
    BundleError, is_terminal, load_building_config, load_bundle)


def _floor_order(floor: str) -> tuple:
    """Katlari sayi sirasina dizer; sayi olmayan sona kalir."""
    try:
        return (0, int(floor))
    except ValueError:
        return (1, floor)


def building_view(maps_root: str) -> dict:
    """building.yaml'daki yayinli katlari arayuz sozlugune cevirir.

    Args:
        maps_root: Paket koku (maps/nav).

    Returns:
        {'floors': [{'floor', 'map_id', 'addresses'}], 'elevators': [{'id', 'priority',
        'enabled', 'stops': [{'floor', 'doors'}]}]}; yuklenemeyen paket atlanir. Ayar dosyasi
        bozuksa listeler bostur ve 'error' nedenini tasir.
    """
    try:
        config = load_building_config(maps_root)
    except BundleError as error:
        return {'floors': [], 'elevators': [], 'error': str(error)}
    floors, stops = [], {}
    for floor in sorted(config['floors'], key=_floor_order):
        entry = config['floors'][floor]
        if not entry['map_id']:
            continue
        try:
            bundle = load_bundle(maps_root, entry['map_id'])
        except (BundleError, OSError, KeyError, TypeError, ValueError):
            continue
        floors.append({'floor': floor, 'map_id': bundle.map_id, 'addresses': [
            {'id': item.address_id, 'name': item.name, 'room': item.room,
             'terminal': is_terminal(item, entry['terminals'])} for item in bundle.addresses]})
        for elevator in bundle.elevators:
            stops.setdefault(elevator.elevator_id, []).append(
                {'floor': floor, 'doors': sorted(elevator.landings)})
    elevators = [{'id': key, 'priority': int(config['elevators'].get(key, {}).get('priority', 0)),
                  'enabled': bool(config['elevators'].get(key, {}).get('enabled', True)),
                  'stops': value} for key, value in stops.items()]
    elevators.sort(key=lambda item: (-item['priority'], item['id']))
    return {'floors': floors, 'elevators': elevators}
