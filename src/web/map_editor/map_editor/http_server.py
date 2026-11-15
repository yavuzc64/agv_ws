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

"""Statik web dosyalarini ve /api/ yollarini sunan stdlib HTTP sunucusu.

ThreadingHTTPServer her istegi ayri is parcaciginda isler; ayni anda birden cok
tarayici baglanabilir. Kayit cakismalari MapStore'da cozulur.
"""

from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
from urllib.parse import unquote, urlsplit

from map_editor.api import ApiResponse, EditorApi

# 4000 x 4000 hucrelik harita base64 ile yaklasik 21 MB eder; pay birakildi.
MAX_REQUEST_BYTES = 64 * 1024 * 1024
INDEX_FILE = 'index.html'
CONTENT_TYPES = {
    '.html': 'text/html; charset=utf-8',
    '.css': 'text/css; charset=utf-8',
    '.mjs': 'text/javascript; charset=utf-8',
    '.js': 'text/javascript; charset=utf-8',
    '.svg': 'image/svg+xml',
    '.png': 'image/png',
}


def resolve_static_path(web_root: Path, url_path: str) -> Path | None:
    """URL yolunu web kok klasoru icindeki bir dosyaya cevirir.

    Yol sozcuksel olarak normalize edilir, sembolik baglar izlenmez: colcon
    --symlink-install kurulu dosyalari kaynak klasore bag olarak koyar ve bunlar
    kok disinda sayilmamalidir. '..' ile kokten cikis yine engellenir.

    Args:
        web_root: Statik dosyalarin kok klasoru.
        url_path: Istek yolu (sorgu metni olmadan).

    Returns:
        Dosya yolu; kok disina cikiyorsa, dosya yoksa veya turu desteklenmiyorsa None.
    """
    root = os.path.abspath(web_root)
    relative = unquote(url_path).lstrip('/') or INDEX_FILE
    candidate = os.path.normpath(os.path.join(root, relative))
    if os.path.commonpath([root, candidate]) != root or not os.path.isfile(candidate):
        return None
    candidate = Path(candidate)
    if candidate.suffix not in CONTENT_TYPES:
        return None
    return candidate


def make_handler(api: EditorApi, web_root: Path) -> type:
    """Istek isleyici sinifini API ve web kokune baglayarak uretir.

    Args:
        api: JSON API.
        web_root: Statik dosyalarin kok klasoru.

    Returns:
        BaseHTTPRequestHandler alt sinifi.
    """

    class EditorRequestHandler(BaseHTTPRequestHandler):
        """Tek bir HTTP istegini API'ye veya statik dosyaya yonlendirir."""

        server_version = 'map_editor/0.1'

        def do_GET(self) -> None:  # noqa: N802 (BaseHTTPRequestHandler adi)
            """GET istegini isler."""
            path = urlsplit(self.path).path
            if path.startswith('/api/'):
                self._send_api(api.handle('GET', path, b''))
                return
            file_path = resolve_static_path(web_root, path)
            if file_path is None:
                self._send_api(ApiResponse(404, {'error': 'dosya bulunamadi'}))
                return
            self._send(HTTPStatus.OK, CONTENT_TYPES[file_path.suffix], file_path.read_bytes())

        def do_POST(self) -> None:  # noqa: N802 (BaseHTTPRequestHandler adi)
            """POST istegini isler; govde boyutunu sinirlar."""
            path = urlsplit(self.path).path
            length = int(self.headers.get('Content-Length') or 0)
            if length < 0 or length > MAX_REQUEST_BYTES:
                self._send_api(ApiResponse(413, {'error': 'istek cok buyuk'}))
                return
            body = self.rfile.read(length)
            self._send_api(api.handle('POST', path, body))

        def _send_api(self, response: ApiResponse) -> None:
            """Cevabi JSON olarak gonderir.

            Args:
                response: Gonderilecek cevap.
            """
            self._send(response.status, 'application/json; charset=utf-8', response.encode())

        def _send(self, status: int, content_type: str, body: bytes) -> None:
            """Onbelleklemeyi kapatarak cevap gonderir.

            Args:
                status: HTTP durum kodu.
                content_type: Content-Type basligi.
                body: Govde.
            """
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            # Harita ve arayuz her acilista guncel olmali.
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format: str, *args) -> None:  # noqa: A002 (ust sinif imzasi)
            """Her istegi stderr'e yazmayi kapatir; node kendi gunlugunu tutar."""

    return EditorRequestHandler


def create_server(api: EditorApi, web_root: Path, bind_address: str,
                  port: int) -> ThreadingHTTPServer:
    """Sunucuyu olusturur ve porta baglar; calistirmak cagirana kalir.

    Args:
        api: JSON API.
        web_root: Statik dosyalarin kok klasoru.
        bind_address: Dinlenecek adres (0.0.0.0 tum aglar).
        port: TCP portu; 0 bos bir port secer.

    Returns:
        Bagli sunucu.
    """
    server = ThreadingHTTPServer((bind_address, port), make_handler(api, web_root))
    server.daemon_threads = True
    return server
