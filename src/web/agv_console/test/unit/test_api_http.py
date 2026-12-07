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

"""API yonlendirmesini ve HTTP sunucusunu sahte koprulu denetler (ROS gerekmez)."""

import json
from pathlib import Path
import threading
from typing import Iterator, Optional
import urllib.error
import urllib.request

from agv_console import api
from agv_console.http_server import make_server, resolve_static_path
import pytest


class FakeBackend:
    """Cagrilari kaydeden sahte ROS koprusu."""

    def __init__(self) -> None:
        """Bos komut kaydiyla baslar."""
        self.commands = []

    def snapshot(self) -> dict:
        """Sabit durum dondurur."""
        return {'mode': 'IDLE'}

    def static_info(self) -> dict:
        """Sabit harita bilgisi dondurur."""
        return {'map_id': 'kat0'}

    def map_list(self) -> dict:
        """Sabit harita listesi dondurur."""
        return {'maps': [{'id': 'kat0'}]}

    def map_file(self, name: str) -> Optional[bytes]:
        """Yalniz map dosyasini bilir."""
        return b'P5\n1 1\n255\n\x00' if name == 'map' else None

    def command(self, name: str, payload: dict) -> dict:
        """Komutu kaydeder."""
        self.commands.append((name, payload))
        return {'ok': True, 'message': 'tamam'}


def test_state_static_and_map_routes() -> None:
    """Durum, harita bilgisi ve PGM yollari dogru cevap verir; bilinmeyen yol 404."""
    backend = FakeBackend()
    assert json.loads(api.handle(backend, 'GET', '/api/state').body) == {'mode': 'IDLE'}
    assert json.loads(api.handle(backend, 'GET', '/api/static').body)['map_id'] == 'kat0'
    pgm = api.handle(backend, 'GET', '/api/map/map')
    assert pgm.status == 200 and pgm.content_type == api.PGM_TYPE
    assert api.handle(backend, 'GET', '/api/map/keepout').status == 404
    assert api.handle(backend, 'GET', '/api/map/..%2Fx').status == 404
    assert api.handle(backend, 'GET', '/api/yok').status == 404


def test_command_routes_validate_name_and_body() -> None:
    """Komutlar adla yonlenir; gecersiz ad 404, gecersiz govde 400 verir."""
    backend = FakeBackend()
    ok = api.handle(backend, 'POST', '/api/command/goal', b'{"x": 1.0, "y": 2.0, "yaw": 0.5}')
    assert ok.status == 200
    assert backend.commands == [('goal', {'x': 1.0, 'y': 2.0, 'yaw': 0.5})]
    assert api.handle(backend, 'POST', '/api/command/format_disk').status == 404
    assert api.handle(backend, 'POST', '/api/command/goal', b'[1]').status == 400
    assert api.handle(backend, 'POST', '/api/command/goal', b'{bozuk').status == 400
    assert api.handle(backend, 'POST', '/api/command/cancel').status == 200


def test_elevator_command_is_routed_with_payload() -> None:
    """Asansor komutu govdesiyle koprunun elevator komutuna iletilir."""
    backend = FakeBackend()
    body = json.dumps({'command': 'start', 'elevator_id': 'a1'}).encode()
    response = api.handle(backend, 'POST', '/api/command/elevator', body)
    assert response.status == 200
    assert backend.commands == [('elevator', {'command': 'start', 'elevator_id': 'a1'})]


def test_static_path_is_confined_to_web_root(tmp_path: Path) -> None:
    """Kok disina cikis, bilinmeyen tur ve olmayan dosya reddedilir."""
    (tmp_path / 'index.html').write_text('<html></html>')
    (tmp_path / 'gizli.txt').write_text('x')
    assert resolve_static_path(tmp_path, '/') == tmp_path / 'index.html'
    assert resolve_static_path(tmp_path, '/../etc/passwd') is None
    assert resolve_static_path(tmp_path, '/gizli.txt') is None
    assert resolve_static_path(tmp_path, '/yok.html') is None
    (tmp_path / 'fonts').mkdir()
    (tmp_path / 'fonts' / 'a.woff2').write_bytes(b'x')
    assert resolve_static_path(tmp_path, '/fonts/a.woff2') == tmp_path / 'fonts' / 'a.woff2'


@pytest.fixture
def server_url(tmp_path: Path) -> Iterator[str]:
    """Sahte koprulu sunucuyu bos portta baslatir, adresi verir ve kapatir."""
    (tmp_path / 'index.html').write_text('<html>merhaba</html>')
    server = make_server(FakeBackend(), tmp_path, '127.0.0.1', 0, 0.05)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield f'http://127.0.0.1:{server.server_address[1]}'
    server.shutdown()
    server.server_close()


def test_http_serves_page_api_and_events(server_url: str) -> None:
    """Sunucu sayfayi, API'yi, POST komutunu ve SSE akisini gercekten sunar."""
    assert b'merhaba' in urllib.request.urlopen(server_url + '/').read()
    assert json.loads(urllib.request.urlopen(server_url + '/api/state').read()) == {
        'mode': 'IDLE'}
    request = urllib.request.Request(
        server_url + '/api/command/cancel', data=b'{}', method='POST')
    assert json.loads(urllib.request.urlopen(request).read())['ok'] is True
    with urllib.request.urlopen(server_url + '/api/events') as stream:
        assert stream.readline().startswith(b'data: {"mode": "IDLE"}')
    with pytest.raises(urllib.error.HTTPError) as error:
        urllib.request.urlopen(server_url + '/yok.html')
    assert error.value.code == 404


def test_map_list_and_set_map_routes() -> None:
    """Harita listesi okunur ve secim komutu koprunun set_map komutuna iletilir."""
    backend = FakeBackend()
    assert json.loads(api.handle(backend, 'GET', '/api/maps').body)['maps'][0]['id'] == 'kat0'
    assert api.handle(backend, 'POST', '/api/command/set_map', b'{"map_id": "kat2"}').status == 200
    assert backend.commands == [('set_map', {'map_id': 'kat2'})]
