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
"""Bolge dogrulama, maske rasterlestirme ve depoya kayit testleri."""

import math
from pathlib import Path

from map_editor.core.map_files import MapMeta, save_map
from map_editor.core.pgm import GrayImage
from map_editor.core.store import MapStore
from map_editor.core.waypoints import validate_waypoints, WaypointError
import pytest
import yaml


def _waypoint(**overrides) -> dict:
    """Varsayilan bir hedef noktasi verir (x=1, y=2, yaw=90 derece)."""
    waypoint = {
        'id': 'dock_1', 'name': 'Sarj', 'type': 'goal',
        'pose': {'position': {'x': 1.0, 'y': 2.0, 'z': 0.0},
                 'orientation': {'x': 0.0, 'y': 0.0, 'z': math.sin(math.pi / 4),
                                 'w': math.cos(math.pi / 4)}},
        'properties': {'tolerance_m': 0.1},
    }
    waypoint.update(overrides)
    return waypoint


@pytest.fixture
def store(tmp_path: Path) -> MapStore:
    """Kokte deneme.yaml bulunan bir depo verir."""
    save_map(tmp_path, MapMeta(resolution_m=0.05, origin=[-1.0, -1.0, 0.0]),
             GrayImage(4, 2, bytes([254] * 8)))
    (tmp_path / 'map.yaml').rename(tmp_path / 'deneme.yaml')
    store = MapStore(tmp_path)
    store.import_map('deneme.yaml', 'kat1')
    return store


def test_valid_document_is_normalized() -> None:
    """Gecerli belge frame_id ve birim kuaterniyonla geri doner."""
    result = validate_waypoints({'waypoints': [_waypoint()]})
    assert result['frame_id'] == 'map'
    orientation = result['waypoints'][0]['pose']['orientation']
    assert math.hypot(orientation['z'], orientation['w']) == pytest.approx(1.0, abs=1e-5)
    assert orientation['x'] == 0.0 and orientation['y'] == 0.0


def test_quaternion_is_normalized_and_sign_fixed() -> None:
    """Olcekli veya negatif w'li kuaterniyon birim ve w >= 0 olur."""
    pose = _waypoint()['pose']
    pose['orientation'] = {'z': -2.0, 'w': -2.0}
    result = validate_waypoints({'waypoints': [_waypoint(pose=pose)]})
    orientation = result['waypoints'][0]['pose']['orientation']
    assert orientation['w'] == pytest.approx(math.sqrt(0.5), abs=1e-5)
    assert orientation['z'] == pytest.approx(math.sqrt(0.5), abs=1e-5)


@pytest.mark.parametrize('bad', [
    {'id': 'Buyuk'}, {'id': ''}, {'type': 'start'},
    {'pose': {'position': {'x': float('nan'), 'y': 0},
              'orientation': {'z': 0, 'w': 1}}},
    {'pose': {'position': {'x': 0, 'y': 0}, 'orientation': {'z': 0, 'w': 0}}},
    {'properties': {'a': [1]}},
])
def test_invalid_waypoint_rejected(bad: dict) -> None:
    """Bozuk nokta alanlari WaypointError ile reddedilir."""
    with pytest.raises(WaypointError):
        validate_waypoints({'waypoints': [_waypoint(**bad)]})


def test_duplicate_ids_rejected() -> None:
    """Ayni kimlikli iki nokta reddedilir."""
    with pytest.raises(WaypointError):
        validate_waypoints({'waypoints': [_waypoint(), _waypoint()]})


def test_save_load_and_inherit(store: MapStore) -> None:
    """Noktalar revizyonla saklanir; gonderilmezse ust revizyondan tasinir."""
    image = GrayImage(4, 2, bytes([254] * 8))
    first = store.save_revision('kat1', 'raw', image, '', [],
                                waypoints={'waypoints': [_waypoint()]})
    loaded = store.load_waypoints('kat1', first['revision'])
    assert [w['id'] for w in loaded['waypoints']] == ['dock_1']
    second = store.save_revision('kat1', first['revision'], image, '', [])
    assert store.load_waypoints('kat1', second['revision']) == loaded
    assert store.load_waypoints('kat1', 'raw')['waypoints'] == []


def test_activation_copies_waypoints_to_map_dir(store: MapStore) -> None:
    """Etkinlestirme noktalari <harita>/waypoints.yaml'a kopyalar; yoksa eskisini siler."""
    image = GrayImage(4, 2, bytes([254] * 8))
    first = store.save_revision('kat1', 'raw', image, '', [],
                                waypoints={'waypoints': [_waypoint()]})
    store.set_active('kat1', first['revision'])
    target = store.store_dir / 'kat1' / 'waypoints.yaml'
    assert yaml.safe_load(target.read_text())['waypoints'][0]['id'] == 'dock_1'
    store.set_active('kat1', 'raw')
    assert not target.exists() or yaml.safe_load(target.read_text())['waypoints'] == []
