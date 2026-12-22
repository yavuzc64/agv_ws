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

from map_editor.core.map_files import load_map, MapMeta, save_map
from map_editor.core.pgm import GrayImage
from map_editor.core.store import MapStore
from map_editor.core.zones import (
    mask_pixel, rasterize_layer, validate_zones, ZoneError)
import pytest
import yaml

META = MapMeta(resolution_m=0.1, origin=[-1.0, -1.0, 0.0])


def _layer(**overrides) -> dict:
    """Varsayilan bir girilmez katmani verir."""
    layer = {
        'id': 'keepout', 'name': 'Girilmez', 'color': '#ef4444', 'mask_value': 100,
        'properties': {'purpose': 'keepout'},
        'zones': [{'id': 'z1', 'name': 'kutu', 'polygon': [[0, 0], [0.5, 0], [0.5, 0.3], [0, 0.3]],
                   'properties': {}}],
    }
    layer.update(overrides)
    return layer


def _scale_value(pixel: int) -> int:
    """map_server scale kipinin (free 0, occupied 1) okuyacagi degeri hesaplar."""
    occupancy = (255 - pixel) / 255.0
    if occupancy >= 1.0:
        return 100
    return round(occupancy * 100.0)


def test_mask_pixel_round_trips_every_value() -> None:
    """0-100 her maske degeri map_server scale kipinde aynen geri okunur."""
    assert all(_scale_value(mask_pixel(v)) == v for v in range(101))


def test_rectangle_zone_fills_expected_cells() -> None:
    """0.5 x 0.3 m dikdortgen 0.1 m cozunurlukte 5 x 3 hucre doldurur."""
    mask = rasterize_layer(validate_zones({'layers': [_layer()]})['layers'][0], META, 20, 20)
    filled = [i for i, v in enumerate(mask.pixels) if v == mask_pixel(100)]
    assert len(filled) == 15
    assert set(mask.pixels) == {255, mask_pixel(100)}
    rows = {i // 20 for i in filled}
    cols = {i % 20 for i in filled}
    # origin -1 m: x 0..0.5 m -> sutun 10..14; y 0..0.3 m -> alttan 10..12 -> ustten 7..9.
    assert cols == {10, 11, 12, 13, 14} and rows == {7, 8, 9}


def test_coordinates_are_rounded() -> None:
    """Kose koordinatlari 0.1 mm'ye yuvarlanir."""
    layer = _layer()
    layer['zones'][0]['polygon'][0] = [16.240000266078525, 4.824997637874295]
    point = validate_zones({'layers': [layer]})['layers'][0]['zones'][0]['polygon'][0]
    assert point == [16.24, 4.825]


def test_overlap_keeps_larger_value() -> None:
    """Ayni katmanda ortusen bolgelerde buyuk deger kalir."""
    layer = _layer(mask_value=40)
    layer['zones'].append({'id': 'z2', 'polygon': [[0.2, 0], [0.9, 0], [0.9, 0.3], [0.2, 0.3]]})
    mask = rasterize_layer(validate_zones({'layers': [layer]})['layers'][0], META, 20, 20)
    assert set(mask.pixels) == {255, mask_pixel(40)}


@pytest.mark.parametrize('bad', [
    {'layers': [_layer(id='Buyuk Harf')]},
    {'layers': [_layer(color='kirmizi')]},
    {'layers': [_layer(mask_value=150)]},
    {'layers': [_layer(zones=[{'id': 'z', 'polygon': [[0, 0], [1, 1]]}])]},
    {'layers': [_layer(), _layer()]},
    {'layers': [_layer(properties={'a': [1, 2]})]},
])
def test_invalid_documents_rejected(bad: dict) -> None:
    """Gecersiz kimlik, renk, deger, cokgen, tekrar ve ozellik reddedilir."""
    with pytest.raises(ZoneError):
        validate_zones(bad)


def test_store_saves_zones_masks_and_activates(tmp_path: Path) -> None:
    """Kayit bolge ve maske yazar; etkinlestirme Nav2 maske isaretcilerini yonlendirir."""
    save_map(tmp_path, META, GrayImage(20, 20, bytes([254] * 400)))
    (tmp_path / 'map.yaml').rename(tmp_path / 'kaynak.yaml')
    store = MapStore(tmp_path)
    store.import_map('kaynak.yaml', 'kat1')
    image = GrayImage(20, 20, bytes([254] * 400))
    store.save_revision('kat1', 'raw', image, '', [], {'layers': [_layer()]})
    revision_dir = store.store_dir / 'kat1' / 'revisions' / 'r0001'
    assert (revision_dir / 'masks' / 'keepout.pgm').is_file()
    assert store.load_zones('kat1', 'r0001')['layers'][0]['zones'][0]['name'] == 'kutu'
    # Bolgesiz kayit ust revizyonun bolgelerini tasir.
    store.save_revision('kat1', 'r0001', image, '', [])
    assert store.load_zones('kat1', 'r0002')['layers'][0]['id'] == 'keepout'
    store.set_active('kat1', 'r0002')
    pointer = store.store_dir / 'kat1' / 'masks' / 'keepout.yaml'
    meta, mask = load_map(pointer)
    assert meta.mode == 'scale' and meta.free_thresh == 0.0 and meta.occupied_thresh == 1.0
    assert mask.pixels.count(mask_pixel(100)) == 15
    index = yaml.safe_load((store.store_dir / 'kat1' / 'masks' / 'index.yaml').read_text())
    assert index['layers'][0]['properties'] == {'purpose': 'keepout'}
    # Bolgesiz revizyon etkinlesince eski isaretci kalkar; revizyondaki maske durur.
    store.set_active('kat1', 'raw')
    assert not pointer.exists()
    assert (revision_dir / 'masks' / 'keepout.pgm').is_file()
