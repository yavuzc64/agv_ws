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

"""Arayuzun JSON API'si: yollari ROS koprusu cagrilarina cevirir (ROS'suz test edilir)."""

from dataclasses import dataclass
import json
from typing import Optional, Protocol

COMMANDS = ('initial_pose', 'goal', 'go_to_address', 'cancel', 'acknowledge', 'reload_map',
            'recovery', 'hold', 'test_mode', 'joystick', 'elevator',
            'set_map', 'mission')
MAP_FILES = ('map', 'keepout', 'speed')
JSON_TYPE = 'application/json; charset=utf-8'
PGM_TYPE = 'image/x-portable-graymap'


class Backend(Protocol):
    """API'nin ihtiyac duydugu ROS koprusu arayuzu."""

    def snapshot(self) -> dict:
        """Anlik durumu dondurur."""

    def static_info(self) -> dict:
        """Harita meta verisini, bolgeleri ve adresleri dondurur."""

    def map_list(self) -> dict:
        """Secilebilir harita paketlerini dondurur."""

    def map_file(self, name: str) -> Optional[bytes]:
        """Harita ya da maske PGM dosyasini dondurur; yoksa None."""

    def command(self, name: str, payload: dict) -> dict:
        """Komutu uygular; {'ok': bool, 'message': str} dondurur."""


@dataclass
class ApiResponse:
    """HTTP cevabi.

    Attributes:
        status: HTTP durum kodu.
        content_type: Icerik turu.
        body: Cevap govdesi.
    """

    status: int
    content_type: str
    body: bytes


def _json(status: int, data: dict) -> ApiResponse:
    """Sozlugu JSON cevabina cevirir.

    Args:
        status: HTTP durum kodu.
        data: Cevap verisi.

    Returns:
        Cevap.
    """
    return ApiResponse(status, JSON_TYPE, json.dumps(data, allow_nan=False).encode())


def _parse_body(raw: bytes) -> Optional[dict]:
    """POST govdesini JSON nesnesi olarak okur.

    Args:
        raw: Govde baytlari (bos olabilir).

    Returns:
        Sozluk; gecersizse None.
    """
    if not raw:
        return {}
    try:
        value = json.loads(raw)
    except ValueError:
        return None
    return value if isinstance(value, dict) else None


def handle(backend: Backend, method: str, path: str, body: bytes = b'') -> ApiResponse:
    """Istekleri isler: /api/ yollarini koprunun ilgili cagrisina yonlendirir.

    Args:
        backend: ROS koprusu.
        method: GET ya da POST.
        path: /api/ ile baslayan yol.
        body: Istek govdesi.

    Returns:
        HTTP cevabi.
    """
    if method == 'GET':
        return _handle_get(backend, path)
    if method == 'POST' and path.startswith('/api/command/'):
        name = path[len('/api/command/'):]
        payload = _parse_body(body)
        if name not in COMMANDS:
            return _json(404, {'ok': False, 'message': f'bilinmeyen komut: {name}'})
        if payload is None:
            return _json(400, {'ok': False, 'message': 'govde JSON nesnesi olmali'})
        return _json(200, backend.command(name, payload))
    return _json(404, {'ok': False, 'message': 'yol yok'})


def _handle_get(backend: Backend, path: str) -> ApiResponse:
    """GET isteklerini isler.

    Args:
        backend: ROS koprusu.
        path: /api/ ile baslayan yol.

    Returns:
        HTTP cevabi.
    """
    if path == '/api/state':
        return _json(200, backend.snapshot())
    if path == '/api/static':
        return _json(200, backend.static_info())
    if path == '/api/maps':
        return _json(200, backend.map_list())
    prefix = '/api/map/'
    if path.startswith(prefix):
        name = path[len(prefix):]
        data = backend.map_file(name) if name in MAP_FILES else None
        if data is None:
            return _json(404, {'ok': False, 'message': f'harita dosyasi yok: {name}'})
        return ApiResponse(200, PGM_TYPE, data)
    return _json(404, {'ok': False, 'message': 'yol yok'})
