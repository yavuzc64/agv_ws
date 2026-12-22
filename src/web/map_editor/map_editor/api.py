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

"""JSON API: HTTP yolunu ve govdesini MapStore cagrilarina cevirir.

HTTP sunucusundan bagimsizdir; testler bu sinifi dogrudan cagirir.

Yollar:
    GET  /api/maps                                 haritalar ve ice aktarilabilir dosyalar
    POST /api/maps/import      {source, map_id}    eski bicimli haritayi kopyalar
    POST /api/maps/new         {map_id, width_m, height_m, resolution, fill}
    GET  /api/maps/<id>                            revizyonlar, etkin ve en son revizyon
    GET  /api/maps/<id>/revisions/<rev>            metadata + base64 piksel
    POST /api/maps/<id>/revisions  {parent, note, width, height, pixels_b64, operations,
                                    zones (istege bagli; yoksa ust revizyonunki),
                                    waypoints (istege bagli; yoksa ust revizyonunki),
                                    edits (istege bagli; filtre/dogrulama kaydi, edits.json),
                                    canvas (istege bagli; kirpma {x0, y0, width, height}),
                                    realign (istege bagli; {origin: [x, y], transform: [...]})}
    POST /api/maps/<id>/active     {revision}
    POST /api/maps/<id>/floor      {floor}         haritanin bina kati
    POST /api/maps/<id>/publish    {}              etkin revizyonu katinin paketi yapar (maps/nav)
    GET  /api/profile                              robot profili (elle kayit > Nav2 dosyasi)
    POST /api/profile/parse {yaml_text}            yuklenen Nav2 dosyasindan ham profil
    GET  /api/alignments                           kat hizalamalari (stale: ham harita degismis)
    POST /api/alignments   {a, b, transform, method, rms_m}   b->a [x, y, yaw] kaydeder
    POST /api/profile      {raw}                   profili map_editor/config/ altina yazar
"""

import base64
import binascii
from dataclasses import dataclass
import json
import math
import re

from map_editor.core.alignments import AlignmentStore
from map_editor.core.map_files import FREE_VALUE, MapFileError, OCCUPIED_VALUE, UNKNOWN_VALUE
from map_editor.core.pgm import GrayImage, PgmError
from map_editor.core.profile import (
    load_profile, parse_nav2_params, ProfileError, save_profile, validate_raw)
from map_editor.core.publish import list_maps_with_floor, publish_map, published_floors
from map_editor.core.store import ConflictError, MapStore, NotFoundError, StoreError
from map_editor.core.waypoints import WaypointError
from map_editor.core.zones import ZoneError

FILL_VALUES = {'free': FREE_VALUE, 'occupied': OCCUPIED_VALUE, 'unknown': UNKNOWN_VALUE}

_MAP_ROUTE = re.compile(r'^/api/maps/([^/]+)$')
_REVISION_ROUTE = re.compile(r'^/api/maps/([^/]+)/revisions/([^/]+)$')
_REVISIONS_ROUTE = re.compile(r'^/api/maps/([^/]+)/revisions$')
_ACTIVE_ROUTE = re.compile(r'^/api/maps/([^/]+)/active$')
_FLOOR_ROUTE = re.compile(r'^/api/maps/([^/]+)/floor$')
_PUBLISH_ROUTE = re.compile(r'^/api/maps/([^/]+)/publish$')


@dataclass
class ApiResponse:
    """API cevabi.

    Attributes:
        status: HTTP durum kodu.
        body: JSON'a cevrilecek veri.
    """

    status: int
    body: dict

    def encode(self) -> bytes:
        """Govdeyi UTF-8 JSON olarak verir.

        Returns:
            Kodlanmis govde.
        """
        return json.dumps(self.body, ensure_ascii=False).encode('utf-8')


class EditorApi:
    """Editor API'sinin yonlendiricisi ve istek dogrulayicisi."""

    def __init__(self, store: MapStore, nav2_params_file: str = '') -> None:
        """Depoya baglanir.

        Args:
            store: Harita deposu.
            nav2_params_file: Robot profili icin Nav2 param dosyasi yolu; bos olabilir.
        """
        self.store = store
        self.nav2_params_file = nav2_params_file
        self.alignments = AlignmentStore(store)

    def handle(self, method: str, path: str, body: bytes) -> ApiResponse:
        """Bir istegi isler; beklenen hatalari 4xx cevaba cevirir.

        Args:
            method: GET veya POST.
            path: Sorgu metni olmayan URL yolu.
            body: Istek govdesi (POST icin JSON).

        Returns:
            Cevap.
        """
        try:
            if method == 'GET':
                return ApiResponse(200, self._route_get(path))
            if method == 'POST':
                return ApiResponse(200, self._route_post(path, _parse_json(body)))
            return ApiResponse(405, {'error': 'desteklenmeyen yontem'})
        except NotFoundError as error:
            return ApiResponse(404, {'error': str(error)})
        except ConflictError as error:
            return ApiResponse(409, {'error': str(error)})
        except (StoreError, MapFileError, PgmError, ZoneError, WaypointError,
                ProfileError) as error:
            return ApiResponse(400, {'error': str(error)})

    def _route_get(self, path: str) -> dict:
        """GET yollarini ilgili isleyiciye yonlendirir.

        Args:
            path: URL yolu.

        Returns:
            Cevap govdesi.
        """
        if path == '/api/maps':
            return {
                'maps': list_maps_with_floor(self.store),
                'published': published_floors(self.store),
                'importable': self.store.list_importable(),
                'maps_dir': str(self.store.maps_dir),
                'data_dir': str(self.store.data_dir),
            }
        if path == '/api/alignments':
            return {'pairs': self.alignments.list_pairs()}
        if path == '/api/profile':
            return load_profile(self.store.config_dir, self.nav2_params_file)
        match = _REVISION_ROUTE.match(path)
        if match:
            return self._get_revision(*match.groups())
        match = _MAP_ROUTE.match(path)
        if match:
            return self._get_map(match.group(1))
        raise NotFoundError('yol bulunamadi: %s' % path)

    def _route_post(self, path: str, data: dict) -> dict:
        """POST yollarini ilgili isleyiciye yonlendirir.

        Args:
            path: URL yolu.
            data: Cozulmus JSON govde.

        Returns:
            Cevap govdesi.
        """
        if path == '/api/maps/import':
            return self.store.import_map(
                _require(data, 'source', str), _require(data, 'map_id', str))
        if path == '/api/maps/new':
            return self._create_blank(data)
        if path == '/api/profile/parse':
            return {'raw': parse_nav2_params(_require(data, 'yaml_text', str)),
                    'source': 'nav2_params_upload'}
        if path == '/api/alignments':
            return self.alignments.save_pair(
                _require(data, 'a', str), _require(data, 'b', str), data.get('transform'),
                _require(data, 'method', str), data.get('rms_m'))
        if path == '/api/profile':
            return save_profile(self.store.config_dir, validate_raw(data.get('raw')))
        match = _REVISIONS_ROUTE.match(path)
        if match:
            return self._save_revision(match.group(1), data)
        match = _ACTIVE_ROUTE.match(path)
        if match:
            return self.store.set_active(match.group(1), _require(data, 'revision', str))
        match = _FLOOR_ROUTE.match(path)
        if match:
            return {'floor': self.store.set_floor(match.group(1), _require(data, 'floor', str))}
        match = _PUBLISH_ROUTE.match(path)
        if match:
            return publish_map(self.store, match.group(1))
        raise NotFoundError('yol bulunamadi: %s' % path)

    def _get_map(self, map_id: str) -> dict:
        """Haritanin revizyon listesini verir.

        Args:
            map_id: Harita kimligi.

        Returns:
            Kimlik, revizyonlar, etkin ve en son revizyon.
        """
        return {
            'id': map_id,
            'revisions': self.store.list_revisions(map_id),
            'active': self.store.get_active(map_id),
            'latest': self.store.latest_revision(map_id),
        }

    def _get_revision(self, map_id: str, revision: str) -> dict:
        """Bir revizyonun haritasini piksellerle birlikte verir.

        Args:
            map_id: Harita kimligi.
            revision: raw veya rNNNN.

        Returns:
            Boyut, metadata ve base64 kodlu satir satir pikseller.
        """
        meta, image = self.store.load_revision(map_id, revision)
        return {
            'id': map_id,
            'revision': revision,
            'width': image.width,
            'height': image.height,
            'meta': meta.to_dict(),
            'pixels_b64': base64.b64encode(image.pixels).decode('ascii'),
            'zones': self.store.load_zones(map_id, revision),
            'waypoints': self.store.load_waypoints(map_id, revision),
            'edits': self.store.load_edits_summary(map_id, revision),
        }

    def _create_blank(self, data: dict) -> dict:
        """Metre cinsinden boyutlardan bos harita olusturur.

        Args:
            data: map_id, width_m, height_m, resolution, fill alanlari.

        Returns:
            Olusturulan haritanin ozeti.
        """
        resolution_m = _require_number(data, 'resolution')
        if resolution_m <= 0.0:
            raise StoreError('cozunurluk pozitif olmali')
        width_cells = math.ceil(_require_number(data, 'width_m') / resolution_m)
        height_cells = math.ceil(_require_number(data, 'height_m') / resolution_m)
        fill = data.get('fill', 'unknown')
        if fill not in FILL_VALUES:
            raise StoreError('fill free, occupied veya unknown olmali')
        return self.store.create_blank(
            _require(data, 'map_id', str), width_cells, height_cells, resolution_m,
            FILL_VALUES[fill])

    def _save_revision(self, map_id: str, data: dict) -> dict:
        """Gelen pikselleri yeni revizyon olarak kaydeder.

        Args:
            map_id: Harita kimligi.
            data: parent, note, width, height, pixels_b64, operations alanlari.

        Returns:
            Yeni revizyonun kaydi.
        """
        try:
            pixels = base64.b64decode(_require(data, 'pixels_b64', str), validate=True)
        except binascii.Error as error:
            raise StoreError('pixels_b64 cozulemedi') from error
        image = GrayImage(_require(data, 'width', int), _require(data, 'height', int), pixels)
        operations = data.get('operations', [])
        if not isinstance(operations, (list, dict)):
            raise StoreError('operations liste veya nesne olmali')
        return self.store.save_revision(
            map_id, _require(data, 'parent', str), image, str(data.get('note', '')), operations,
            data.get('zones'), data.get('edits'), data.get('canvas'),
            data.get('waypoints'), data.get('realign'))


def _parse_json(body: bytes) -> dict:
    """Istek govdesini JSON nesnesi olarak cozer.

    Args:
        body: Ham govde.

    Returns:
        Sozluk.
    """
    try:
        data = json.loads(body.decode('utf-8')) if body else {}
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise StoreError('govde gecerli JSON degil') from error
    if not isinstance(data, dict):
        raise StoreError('govde JSON nesnesi olmali')
    return data


def _require(data: dict, key: str, expected_type: type):
    """Zorunlu alani tipini denetleyerek verir.

    Args:
        data: Govde.
        key: Alan adi.
        expected_type: Beklenen Python tipi.

    Returns:
        Alan degeri.
    """
    value = data.get(key)
    if isinstance(value, bool) or not isinstance(value, expected_type):
        raise StoreError('%s alani eksik veya hatali' % key)
    return value


def _require_number(data: dict, key: str) -> float:
    """Zorunlu sayisal alani float olarak verir.

    Args:
        data: Govde.
        key: Alan adi.

    Returns:
        Sonlu sayi.
    """
    value = data.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise StoreError('%s alani sayi olmali' % key)
    return float(value)
