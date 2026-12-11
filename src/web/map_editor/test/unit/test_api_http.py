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
"""EditorApi ve HTTP sunucusu testleri; gercek soket localhost'ta bos portta acilir."""

import base64
import json
from pathlib import Path
import threading
import urllib.error
import urllib.request

from map_editor.api import EditorApi
from map_editor.core.store import MapStore
from map_editor.http_server import create_server, resolve_static_path
import pytest


@pytest.fixture
def api(tmp_path: Path) -> EditorApi:
    """Bos bir depo uzerinde API verir."""
    return EditorApi(MapStore(tmp_path / 'maps'))


def _post(api: EditorApi, path: str, data: dict):
    """Govdeyi JSON POST olarak gonderir."""
    return api.handle('POST', path, json.dumps(data).encode())


def test_blank_edit_save_activate_flow(api: EditorApi) -> None:
    """Bos harita olustur, oku, degistir, kaydet ve etkinlestir akisi calisir."""
    created = _post(api, '/api/maps/new', {
        'map_id': 'cizim', 'width_m': 1.0, 'height_m': 0.5, 'resolution': 0.1, 'fill': 'free'})
    assert created.status == 200
    loaded = api.handle('GET', '/api/maps/cizim/revisions/raw', b'')
    assert (loaded.body['width'], loaded.body['height']) == (10, 5)
    pixels = bytearray(base64.b64decode(loaded.body['pixels_b64']))
    pixels[0] = 0
    saved = _post(api, '/api/maps/cizim/revisions', {
        'parent': 'raw', 'note': 'test', 'width': 10, 'height': 5,
        'pixels_b64': base64.b64encode(bytes(pixels)).decode(), 'operations': []})
    assert saved.status == 200 and saved.body['revision'] == 'r0001'
    assert _post(api, '/api/maps/cizim/active', {'revision': 'r0001'}).status == 200
    info = api.handle('GET', '/api/maps/cizim', b'').body
    assert info['active'] == 'r0001' and info['latest'] == 'r0001'


def test_bad_requests_are_4xx(api: EditorApi) -> None:
    """Hatali istekler istisna yerine 4xx cevap uretir."""
    assert api.handle('GET', '/api/maps/yok', b'').status == 404
    assert api.handle('POST', '/api/maps/new', b'{bozuk').status == 400
    assert _post(api, '/api/maps/new', {'map_id': 'a', 'resolution': 0.1}).status == 400
    assert _post(api, '/api/maps/new', {
        'map_id': 'a', 'width_m': 1, 'height_m': 1, 'resolution': 0.1, 'fill': 'mor',
    }).status == 400
    assert api.handle('DELETE', '/api/maps', b'').status == 405


def test_static_path_cannot_escape_root(tmp_path: Path) -> None:
    """Statik dosya yolu web kokunun disina cikamaz."""
    (tmp_path / 'web').mkdir()
    (tmp_path / 'web' / 'index.html').write_text('<html></html>')
    (tmp_path / 'secret.html').write_text('gizli')
    index = (tmp_path / 'web' / 'index.html').resolve()
    assert resolve_static_path(tmp_path / 'web', '/') == index
    assert resolve_static_path(tmp_path / 'web', '/../secret.html') is None
    assert resolve_static_path(tmp_path / 'web', '/%2e%2e/secret.html') is None


def test_static_path_follows_install_symlinks(tmp_path: Path) -> None:
    """Symlink-install ile kokun disina isaret eden kurulu dosya yine sunulur."""
    (tmp_path / 'src').mkdir()
    (tmp_path / 'src' / 'main.mjs').write_text('export {};')
    (tmp_path / 'share').mkdir()
    (tmp_path / 'share' / 'main.mjs').symlink_to(tmp_path / 'src' / 'main.mjs')
    assert resolve_static_path(tmp_path / 'share', '/main.mjs') is not None


def test_http_server_serves_api_and_static(api: EditorApi, tmp_path: Path) -> None:
    """Gercek sunucu statik dosyayi ve API'yi sunar, bilinmeyen yola 404 doner."""
    web_root = tmp_path / 'web'
    web_root.mkdir()
    (web_root / 'index.html').write_text('<title>Harita</title>')
    server = create_server(api, web_root, '127.0.0.1', 0)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base = 'http://127.0.0.1:%d' % server.server_address[1]
    try:
        with urllib.request.urlopen(base + '/') as response:
            assert b'Harita' in response.read()
        with urllib.request.urlopen(base + '/api/maps') as response:
            assert json.loads(response.read())['maps'] == []
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(base + '/yok.html')
        assert error.value.code == 404
    finally:
        server.shutdown()
        server.server_close()


def test_floor_and_publish(tmp_path) -> None:
    """Kat girilmeden yayin reddedilir; yayin paketi ve building.yaml'i yazar."""
    store = MapStore(tmp_path)
    api = EditorApi(store)
    store.create_blank('zemin', 10, 10, 0.05, 254)
    publish = '/api/maps/zemin/publish'
    assert api.handle('POST', publish, b'{}').status == 400
    assert api.handle('POST', '/api/maps/zemin/floor', b'{"floor": "x"}').status == 400
    assert api.handle('POST', '/api/maps/zemin/floor', b'{"floor": "0"}').status == 200
    reply = api.handle('POST', publish, b'{}')
    assert reply.status == 200, reply.body
    assert reply.body['map_id'] == 'zemin'
    assert reply.body['published']['0'] == {'map_id': 'zemin', 'editor_map': 'zemin'}
    assert (tmp_path / 'nav' / 'zemin' / 'manifest.yaml').is_file()
    listed = api.handle('GET', '/api/maps', b'').body
    assert listed['maps'][0]['floor'] == '0' and '0' in listed['published']
