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

"""Statik dosyalari, /api/ yollarini ve SSE olay akisini sunan stdlib HTTP sunucusu."""

from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import time
from urllib.parse import unquote, urlsplit

from agv_console import api as console_api

MAX_REQUEST_BYTES = 64 * 1024
INDEX_FILE = 'index.html'
EVENTS_PATH = '/api/events'
CONTENT_TYPES = {
    '.html': 'text/html; charset=utf-8',
    '.css': 'text/css; charset=utf-8',
    '.mjs': 'text/javascript; charset=utf-8',
    '.woff2': 'font/woff2',
}


def resolve_static_path(web_root: Path, url_path: str) -> Path | None:
    """URL yolunu web kokundeki bir dosyaya cevirir; kok disina cikisi engeller.

    Args:
        web_root: Statik dosyalarin kok klasoru.
        url_path: Istek yolu.

    Returns:
        Dosya yolu; bulunamazsa, kok disindaysa ya da turu desteklenmiyorsa None.
    """
    root = os.path.abspath(web_root)
    relative = unquote(url_path).lstrip('/') or INDEX_FILE
    candidate = os.path.normpath(os.path.join(root, relative))
    if os.path.commonpath([root, candidate]) != root or not os.path.isfile(candidate):
        return None
    path = Path(candidate)
    return path if path.suffix in CONTENT_TYPES else None


def make_handler(backend, web_root: Path, events_period_s: float) -> type:
    """Istek isleyici sinifini ROS koprusune ve web kokune baglayarak uretir.

    Args:
        backend: ROS koprusu.
        web_root: Statik dosya klasoru.
        events_period_s: SSE durum yayin periyodu [s].

    Returns:
        BaseHTTPRequestHandler alt sinifi.
    """

    class ConsoleRequestHandler(BaseHTTPRequestHandler):
        """Tek bir HTTP istegini API'ye, olay akisina ya da statik dosyaya yonlendirir."""

        def log_message(self, format: str, *args) -> None:  # noqa: A002
            """Her istegi terminale yazmaz (durum 2 Hz akar)."""

        def _send(self, response: console_api.ApiResponse) -> None:
            """Cevabi gonderir (API yaniti).

            Args:
                response: Cevap.
            """
            self.send_response(response.status)
            self.send_header('Content-Type', response.content_type)
            self.send_header('Content-Length', str(len(response.body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(response.body)

        def do_GET(self) -> None:  # noqa: N802
            """Isteklere gore API, olay akisi ya da statik dosya cevabi verir."""
            path = urlsplit(self.path).path
            if path == EVENTS_PATH:
                self._stream_events()
            elif path.startswith('/api/'):
                self._send(console_api.handle(backend, 'GET', path))
            else:
                self._send_static(path)

        def do_POST(self) -> None:  # noqa: N802
            """Komut isteklerini cevaplar."""
            length = int(self.headers.get('Content-Length') or 0)
            if length > MAX_REQUEST_BYTES:
                self.send_error(HTTPStatus.REQUEST_ENTITY_TOO_LARGE)
                return
            body = self.rfile.read(length)
            self._send(console_api.handle(
                backend, 'POST', urlsplit(self.path).path, body))

        def _send_static(self, path: str) -> None:
            """Statik dosyayi gonderir.

            Args:
                path: Istek yolu.
            """
            file_path = resolve_static_path(web_root, path)
            if file_path is None:
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            data = file_path.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header('Content-Type', CONTENT_TYPES[file_path.suffix])
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def _stream_events(self) -> None:
            """Durumu istemci baglanti kesene kadar events_period_s'de bir gonderir (SSE)."""
            self.send_response(HTTPStatus.OK)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                while True:
                    data = json.dumps(backend.snapshot(), allow_nan=False)
                    self.wfile.write(f'data: {data}\n\n'.encode())
                    self.wfile.flush()
                    time.sleep(events_period_s)
            except (BrokenPipeError, ConnectionResetError):
                return

    return ConsoleRequestHandler


def make_server(backend, web_root: Path, address: str, port: int,
                events_period_s: float) -> ThreadingHTTPServer:
    """HTTP sunucusunu kurar; her istek ayri is parcaciginda islenir.

    Args:
        backend: ROS koprusu.
        web_root: Statik dosya klasoru.
        address: Dinlenecek adres.
        port: TCP portu (0 = bos port).
        events_period_s: SSE periyodu [s].

    Returns:
        Henuz baslatilmamis sunucu.
    """
    server = ThreadingHTTPServer(
        (address, port), make_handler(backend, web_root, events_period_s))
    server.daemon_threads = True
    return server
