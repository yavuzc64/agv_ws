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
"""edits.json kaydi, kirmizi rapor onayi ve round-trip denetimi testleri."""

import base64
import json
from pathlib import Path

from map_editor.api import EditorApi
from map_editor.core.map_files import MapMeta, trinary_labels
from map_editor.core.store import MapStore
import pytest


@pytest.fixture
def api(tmp_path: Path) -> EditorApi:
    """Bos 10x5 haritasi olan bir API verir."""
    editor_api = EditorApi(MapStore(tmp_path / 'maps'))
    editor_api.handle('POST', '/api/maps/new', json.dumps({
        'map_id': 'a', 'width_m': 1.0, 'height_m': 0.5, 'resolution': 0.1,
        'fill': 'free'}).encode())
    return editor_api


def _map_dir(tmp_path: Path) -> Path:
    """Fikstur haritasi a'nin depo klasorunu verir."""
    return tmp_path / 'maps' / 'map_editor' / 'maps' / 'a'


def _save(api: EditorApi, edits: dict | None):
    """10x5 haritayi verilen edits ile kaydeder."""
    pixels = bytearray([254] * 50)
    pixels[0] = 0
    body = {'parent': 'raw', 'note': 't', 'width': 10, 'height': 5,
            'pixels_b64': base64.b64encode(bytes(pixels)).decode(), 'operations': []}
    if edits is not None:
        body['edits'] = edits
    return api.handle('POST', '/api/maps/a/revisions', json.dumps(body).encode())


def test_trinary_labels_follow_thresholds() -> None:
    """0, 205 ve 254 degerleri varsayilan esiklerle dolu, bilinmeyen ve bos olur."""
    meta = MapMeta(resolution_m=0.05)
    assert list(trinary_labels(bytes([0, 205, 254, 80, 250]), meta)) == [0, 2, 1, 0, 1]


def test_edits_json_is_written_with_hashes(api: EditorApi, tmp_path: Path) -> None:
    """Kayit edits.json uretir; hash ve tarayici alanlari icinde olur, ozet okunur."""
    response = _save(api, {'report': {'level': 'yellow', 'red': False}, 'filters': [1]})
    assert response.status == 200
    path = _map_dir(tmp_path) / 'revisions' / 'r0001' / 'edits.json'
    record = json.loads(path.read_text())
    assert len(record['raw_pgm_sha256']) == 64 and record['filters'] == [1]
    revision = api.handle('GET', '/api/maps/a/revisions/r0001', b'').body
    assert revision['edits'] == {'level': 'yellow', 'red': False, 'approved_red': False}


def test_red_report_needs_approval(api: EditorApi, tmp_path: Path) -> None:
    """Onaysiz kirmizi rapor 409 verir ve revizyon olusmaz; onayla kayit yapilir."""
    red = {'report': {'level': 'red', 'red': True}}
    response = _save(api, red)
    assert response.status == 409
    assert list((_map_dir(tmp_path) / 'revisions').glob('r*')) == []
    assert _save(api, {**red, 'approved_red': True}).status == 200
    summary = api.handle('GET', '/api/maps/a/revisions/r0001', b'').body['edits']
    assert summary['red'] and summary['approved_red']


def test_save_without_edits_still_works(api: EditorApi, tmp_path: Path) -> None:
    """Edits gonderilmezse eski davranis korunur ve edits.json yazilmaz."""
    assert _save(api, None).status == 200
    assert not (_map_dir(tmp_path) / 'revisions' / 'r0001' / 'edits.json').exists()
    assert api.handle('GET', '/api/maps/a/revisions/r0001', b'').body['edits'] is None


def test_bad_edits_are_rejected(api: EditorApi) -> None:
    """Nesne olmayan edits 400 verir."""
    assert _save(api, 'metin').status == 400
