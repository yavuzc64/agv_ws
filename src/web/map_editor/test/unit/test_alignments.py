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
"""Kat hizalama deposu ve API testleri."""

import json
import math
from pathlib import Path

from map_editor.api import EditorApi
from map_editor.core.alignments import AlignmentStore, invert_transform
from map_editor.core.store import MapStore, StoreError
import pytest
import yaml


@pytest.fixture
def api(tmp_path: Path) -> EditorApi:
    """Iki bos haritali (kat1, kat2) API verir."""
    editor_api = EditorApi(MapStore(tmp_path / 'maps'))
    for map_id in ('kat1', 'kat2'):
        editor_api.handle('POST', '/api/maps/new', json.dumps({
            'map_id': map_id, 'width_m': 2, 'height_m': 2, 'resolution': 0.1,
            'fill': 'free'}).encode())
    return editor_api


def _post(api: EditorApi, body: dict):
    """Hizalama kaydeder ve cevabi verir."""
    return api.handle('POST', '/api/alignments', json.dumps(body).encode())


def test_invert_transform_round_trip() -> None:
    """Donusum ile tersinin bilesimi ozdestir."""
    original = [1.5, -2.0, 0.4]
    x, y, yaw = original
    inverse = invert_transform(original)
    px, py = 3.0, 1.0
    mx = math.cos(yaw) * px - math.sin(yaw) * py + x
    my = math.sin(yaw) * px + math.cos(yaw) * py + y
    bx = math.cos(inverse[2]) * mx - math.sin(inverse[2]) * my + inverse[0]
    by = math.sin(inverse[2]) * mx + math.cos(inverse[2]) * my + inverse[1]
    assert (bx, by) == pytest.approx((px, py))


def test_save_and_list_in_config_dir(api: EditorApi) -> None:
    """Hizalama config klasorune yazilir, haritalarin dosyalarina dokunulmaz."""
    store = api.store
    before = (store.store_dir / 'kat1' / 'raw' / 'map.yaml').read_bytes()
    body = {'a': 'kat1', 'b': 'kat2', 'transform': [1.0, 2.0, 0.1], 'method': 'manual'}
    saved = _post(api, body)
    assert saved.status == 200 and saved.body['stale'] is False
    listed = api.handle('GET', '/api/alignments', b'').body['pairs']
    assert len(listed) == 1 and listed[0]['transform'] == [1.0, 2.0, 0.1]
    assert (store.config_dir / 'alignments.yaml').is_file()
    assert (store.store_dir / 'kat1' / 'raw' / 'map.yaml').read_bytes() == before
    assert not (store.maps_dir / 'alignments.yaml').exists()


def test_reverse_order_is_inverted_and_history_kept(api: EditorApi) -> None:
    """Ters sirayla verilen donusum cevrilir; eski deger history'ye gider."""
    _post(api, {'a': 'kat2', 'b': 'kat1', 'transform': [1.0, 2.0, 0.3], 'method': 'manual'})
    pair = api.handle('GET', '/api/alignments', b'').body['pairs'][0]
    assert (pair['a'], pair['b']) == ('kat1', 'kat2')
    assert pair['transform'] == pytest.approx(invert_transform([1.0, 2.0, 0.3]), abs=1e-6)
    _post(api, {'a': 'kat1', 'b': 'kat2', 'transform': [0.0, 0.0, 0.0], 'method': 'identity'})
    pairs = api.handle('GET', '/api/alignments', b'').body['pairs']
    assert len(pairs) == 1 and len(pairs[0]['history']) == 1


def test_rejects_bad_input(api: EditorApi) -> None:
    """Gecersiz donusum, yontem, ayni harita ve bilinmeyen harita reddedilir."""
    good = {'a': 'kat1', 'b': 'kat2', 'transform': [0, 0, 0], 'method': 'manual'}
    assert _post(api, {**good, 'transform': [0, 0]}).status == 400
    assert _post(api, {**good, 'transform': [0, 0, float('nan')]}).status == 400
    assert _post(api, {**good, 'transform': [5000, 0, 0]}).status == 400
    assert _post(api, {**good, 'method': 'sihir'}).status == 400
    assert _post(api, {**good, 'b': 'kat1'}).status == 400
    assert _post(api, {**good, 'b': 'yok'}).status == 404
    with pytest.raises(StoreError):
        AlignmentStore(api.store).save_pair('kat1', 'kat2', [0, 0, 0], 'manual', rms_m=-1)


def test_stale_when_raw_changes(api: EditorApi) -> None:
    """Ham harita degisirse cift eski (stale) isaretlenir."""
    _post(api, {'a': 'kat1', 'b': 'kat2', 'transform': [0, 0, 0], 'method': 'manual'})
    raw = api.store.store_dir / 'kat1' / 'raw' / 'map.pgm'
    raw.write_bytes(raw.read_bytes() + b'\x00')
    assert api.handle('GET', '/api/alignments', b'').body['pairs'][0]['stale'] is True
    data = yaml.safe_load((api.store.config_dir / 'alignments.yaml').read_text())
    assert data['version'] == 1
