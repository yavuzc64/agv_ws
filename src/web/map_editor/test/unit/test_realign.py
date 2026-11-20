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

from pathlib import Path

from map_editor.core.map_files import MapMeta, save_map
from map_editor.core.pgm import GrayImage
from map_editor.core.store import MapStore, StoreError
import pytest


@pytest.fixture
def store(tmp_path: Path) -> MapStore:
    """Kokte deneme.yaml bulunan ve kat1 olarak iceri alinmis bir depo verir."""
    save_map(tmp_path, MapMeta(resolution_m=0.05, origin=[-1.0, -1.0, 0.0]),
             GrayImage(4, 2, bytes([254] * 8)))
    (tmp_path / 'map.yaml').rename(tmp_path / 'deneme.yaml')
    store = MapStore(tmp_path)
    store.import_map('deneme.yaml', 'kat1')
    return store


def test_realign_changes_origin_and_size_and_keeps_parent(store: MapStore) -> None:
    """Hizalama kaydi yeni origin ve boyutla yeni revizyon yazar; ust revizyon degismez."""
    image = GrayImage(6, 5, bytes([254] * 30))
    record = store.save_revision(
        'kat1', 'raw', image, '', [],
        realign={'origin': [0.5, -0.25], 'transform': [1.5, 0.75, 0.2]})
    meta, loaded = store.load_revision('kat1', record['revision'])
    assert (loaded.width, loaded.height) == (6, 5)
    assert meta.origin == [0.5, -0.25, 0.0]
    assert record['realign']['parent_width'] == 4
    parent_meta, parent_image = store.load_revision('kat1', 'raw')
    assert parent_meta.origin == [-1.0, -1.0, 0.0]
    assert (parent_image.width, parent_image.height) == (4, 2)


def test_realign_keeps_zones_and_waypoints_when_not_given(store: MapStore) -> None:
    """Bolge ve nokta gonderilmezse ust revizyondan tasinir (degismeden)."""
    image = GrayImage(4, 2, bytes([254] * 8))
    zone = {'layers': [{'id': 'k', 'name': 'K', 'zones': [
        {'id': 'z1', 'polygon': [[0, 0], [0.1, 0], [0.1, 0.1]]}]}]}
    first = store.save_revision('kat1', 'raw', image, '', [], zones=zone)
    second = store.save_revision(
        'kat1', first['revision'], image, '', [],
        realign={'origin': [0.0, 0.0], 'transform': [1.0, 1.0, 0.0]})
    assert store.load_zones('kat1', second['revision'])['layers'][0]['zones'][0]['id'] == 'z1'


@pytest.mark.parametrize('realign', [
    {'origin': [0.0], 'transform': [0, 0, 0]},
    {'origin': [float('nan'), 0.0], 'transform': [0, 0, 0]},
    {'origin': [0.0, 0.0], 'transform': [0, 0]},
    {'origin': [0.0, 0.0]},
    'x',
])
def test_realign_rejects_bad_definition(store: MapStore, realign) -> None:
    """Eksik veya sonlu olmayan realign tanimi reddedilir."""
    with pytest.raises(StoreError):
        store.save_revision('kat1', 'raw', GrayImage(4, 2, bytes([254] * 8)), '', [],
                            realign=realign)


def test_realign_and_canvas_are_exclusive(store: MapStore) -> None:
    """Kirpma tuvali ve realign birlikte verilirse reddedilir."""
    with pytest.raises(StoreError):
        store.save_revision(
            'kat1', 'raw', GrayImage(4, 2, bytes([254] * 8)), '', [],
            canvas={'x0': 0, 'y0': 0, 'width': 4, 'height': 2},
            realign={'origin': [0.0, 0.0], 'transform': [0, 0, 0]})
