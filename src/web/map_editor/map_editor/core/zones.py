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

"""Bolge katmanlari: dogrulama ve Nav2 maske goruntusune rasterlestirme.

Bolgeler map cercevesinde metre cinsinden cokgenlerdir. Katmanlarin anlami (girilmez,
guvenli, yavas...) bu modulde sabit degildir; her katman bir maske degeri (0-100) ve
serbest ozellikler tasir, anlamini navigasyon tarafi belirler.

Maske bicimi: harita ile ayni boyut, cozunurluk ve origin; map_server 'scale' kipi,
free_thresh 0.0, occupied_thresh 1.0. Bu ayarla bolge disi 0, bolge ici tam olarak
mask_value (0-100) okunur. Ayni katmanda ortusen bolgelerde en buyuk deger gecerlidir.
"""

import math
import re

from map_editor.core.map_files import MapMeta
from map_editor.core.pgm import GrayImage

ZONES_VERSION = 1
LAYER_ID_PATTERN = re.compile(r'^[a-z0-9][a-z0-9_]{0,47}$')
COLOR_PATTERN = re.compile(r'^#[0-9a-fA-F]{6}$')
MAX_LAYERS = 64
MAX_ZONES_PER_LAYER = 1000
MAX_POLYGON_POINTS = 2000
MAX_NAME_LENGTH = 120
MAX_PROPERTIES = 50
MAX_MASK_VALUE = 100
# Kose koordinatlari bu kadar ondalikla saklanir [m]; 0.1 mm hucreden (>= 1 cm) cok kucuk,
# YAML'i okunur tutar.
COORDINATE_DECIMALS = 4
# Bolge disi piksel: scale kipinde doluluk 0.
MASK_BACKGROUND_PIXEL = 255
MASK_FREE_THRESH = 0.0
MASK_OCCUPIED_THRESH = 1.0


class ZoneError(ValueError):
    """Bolge belgesi gecersiz oldugunda atilir; mesaj kullaniciya gosterilebilir."""


def empty_zones() -> dict:
    """Bos bolge belgesini verir.

    Returns:
        Katmansiz bolge belgesi.
    """
    return {'version': ZONES_VERSION, 'frame': 'map', 'layers': []}


def _check_name(value, label: str) -> str:
    """Ad alanini metin olarak denetler.

    Args:
        value: Gelen deger.
        label: Hata mesajinda kullanilacak alan adi.

    Returns:
        Kirpilmis ad.
    """
    if not isinstance(value, str) or not value.strip():
        raise ZoneError('%s bos olamaz' % label)
    return value.strip()[:MAX_NAME_LENGTH]


def _check_properties(value) -> dict:
    """Serbest ozellikleri denetler: metin anahtar, basit deger.

    Args:
        value: Gelen sozluk.

    Returns:
        Denetlenmis kopya.
    """
    if value is None:
        return {}
    if not isinstance(value, dict) or len(value) > MAX_PROPERTIES:
        raise ZoneError('ozellikler en fazla %d anahtarli bir sozluk olmali' % MAX_PROPERTIES)
    result = {}
    for key, item in value.items():
        if not isinstance(key, str) or not key.strip():
            raise ZoneError('ozellik anahtari bos olamaz')
        if item is not None and not isinstance(item, (str, int, float, bool)):
            raise ZoneError('ozellik degeri metin, sayi veya mantiksal olmali: %s' % key)
        if isinstance(item, float) and not math.isfinite(item):
            raise ZoneError('ozellik degeri sonlu olmali: %s' % key)
        result[key.strip()[:MAX_NAME_LENGTH]] = item
    return result


def _check_polygon(value) -> list[list[float]]:
    """Cokgeni [[x, y], ...] metre listesi olarak denetler.

    Args:
        value: Gelen liste.

    Returns:
        Float listesi.
    """
    if not isinstance(value, list) or not 3 <= len(value) <= MAX_POLYGON_POINTS:
        raise ZoneError('cokgen 3 ile %d kose arasinda olmali' % MAX_POLYGON_POINTS)
    points = []
    for point in value:
        if (not isinstance(point, (list, tuple)) or len(point) != 2
                or not all(isinstance(c, (int, float)) and not isinstance(c, bool)
                           and math.isfinite(c) for c in point)):
            raise ZoneError('cokgen kosesi [x, y] sonlu sayi cifti olmali')
        points.append([round(float(point[0]), COORDINATE_DECIMALS),
                       round(float(point[1]), COORDINATE_DECIMALS)])
    return points


def _check_zone(value, layer_id: str) -> dict:
    """Tek bir bolgeyi denetler.

    Args:
        value: Gelen bolge.
        layer_id: Hata mesajlari icin katman kimligi.

    Returns:
        Denetlenmis bolge.
    """
    if not isinstance(value, dict):
        raise ZoneError('bolge nesne olmali (%s)' % layer_id)
    zone_id = value.get('id')
    if not isinstance(zone_id, str) or not zone_id:
        raise ZoneError('bolge kimligi eksik (%s)' % layer_id)
    return {
        'id': zone_id[:MAX_NAME_LENGTH],
        'name': str(value.get('name') or '')[:MAX_NAME_LENGTH],
        'polygon': _check_polygon(value.get('polygon')),
        'properties': _check_properties(value.get('properties')),
    }


def _check_layer(value) -> dict:
    """Tek bir katmani ve bolgelerini denetler.

    Args:
        value: Gelen katman.

    Returns:
        Denetlenmis katman.
    """
    if not isinstance(value, dict):
        raise ZoneError('katman nesne olmali')
    layer_id = value.get('id')
    if not isinstance(layer_id, str) or not LAYER_ID_PATTERN.match(layer_id):
        raise ZoneError('katman kimligi kucuk harf, rakam ve _ icermeli: %r' % layer_id)
    color = value.get('color', '#ef4444')
    if not isinstance(color, str) or not COLOR_PATTERN.match(color):
        raise ZoneError('katman rengi #rrggbb olmali (%s)' % layer_id)
    mask_value = value.get('mask_value', MAX_MASK_VALUE)
    if (isinstance(mask_value, bool) or not isinstance(mask_value, int)
            or not 0 <= mask_value <= MAX_MASK_VALUE):
        raise ZoneError('maske degeri 0-100 arasi tamsayi olmali (%s)' % layer_id)
    zones = value.get('zones', [])
    if not isinstance(zones, list) or len(zones) > MAX_ZONES_PER_LAYER:
        raise ZoneError(
            'katmanda en fazla %d bolge olabilir (%s)' % (MAX_ZONES_PER_LAYER, layer_id))
    return {
        'id': layer_id,
        'name': _check_name(value.get('name'), 'katman adi'),
        'color': color.lower(),
        'mask_value': mask_value,
        'visible': bool(value.get('visible', True)),
        'properties': _check_properties(value.get('properties')),
        'zones': [_check_zone(zone, layer_id) for zone in zones],
    }


def validate_zones(document) -> dict:
    """Bolge belgesini denetler ve normallestirir.

    Args:
        document: Arayuzden gelen veya diskten okunan belge; None bos belge sayilir.

    Returns:
        Normallestirilmis belge.

    Raises:
        ZoneError: Belge gecersizse.
    """
    if document is None:
        return empty_zones()
    if not isinstance(document, dict):
        raise ZoneError('bolge belgesi nesne olmali')
    layers = document.get('layers', [])
    if not isinstance(layers, list) or len(layers) > MAX_LAYERS:
        raise ZoneError('en fazla %d bolge katmani olabilir' % MAX_LAYERS)
    checked = [_check_layer(layer) for layer in layers]
    ids = [layer['id'] for layer in checked]
    if len(set(ids)) != len(ids):
        raise ZoneError('katman kimlikleri benzersiz olmali')
    return {'version': ZONES_VERSION, 'frame': 'map', 'layers': checked}


def mask_pixel(mask_value: int) -> int:
    """Maske degerini (0-100) scale kipindeki PGM piksel degerine cevirir.

    map_server scale kipi doluluk = (255 - piksel) / 255 hesaplar ve free_thresh 0,
    occupied_thresh 1 ile degeri round(doluluk * 100) okur; bu fonksiyon tersini alir.

    Args:
        mask_value: 0-100.

    Returns:
        0-255 piksel degeri.
    """
    return int(round(MASK_BACKGROUND_PIXEL * (1.0 - mask_value / MAX_MASK_VALUE)))


def _polygon_to_cells(polygon: list[list[float]], meta: MapMeta,
                      height: int) -> list[tuple[float, float]]:
    """Metre koselerini surekli hucre koordinatina (y asagi) cevirir.

    Args:
        polygon: map cercevesinde [x, y] metre.
        meta: Harita metadatasi (origin yaw 0 varsayilir).
        height: Harita yuksekligi [hucre].

    Returns:
        Hucre koordinatlari; hucre (i, j) merkezi (i + 0.5, j + 0.5).
    """
    origin_x, origin_y = meta.origin[0], meta.origin[1]
    resolution = meta.resolution_m
    return [((x - origin_x) / resolution, height - (y - origin_y) / resolution)
            for x, y in polygon]


def fill_polygon(pixels: bytearray, width: int, height: int,
                 corners: list[tuple[float, float]], value: int) -> None:
    """Merkezi cokgen icinde kalan hucrelere degeri yazar; daha buyuk doluluk korunur.

    Tarama cizgisi, cift-tek kurali: her satirin hucre merkezi yuksekliginde kenar
    kesisimleri siralanir ve ciftler arasindaki hucreler doldurulur. Kenarin alt ucu
    dahil, ust ucu haric sayilir ki ayni koseden gecen iki kenar iki kez sayilmasin.
    Tarayicidaki fillPolygonContinuous ile ayni kuraldir. Piksel kucukse doluluk
    buyuktur; bu yuzden ortusmede kucuk piksel (buyuk deger) kalir.

    Args:
        pixels: Satir satir maske pikselleri, yerinde degisir.
        width: Genislik [hucre].
        height: Yukseklik [hucre].
        corners: Surekli hucre koordinatli koseler.
        value: Yazilacak piksel degeri.
    """
    ys = [y for _, y in corners]
    top = max(0, math.floor(min(ys)))
    bottom = min(height - 1, math.ceil(max(ys)))
    count = len(corners)
    for row in range(top, bottom + 1):
        scan_y = row + 0.5
        crossings = []
        for k in range(count):
            ax, ay = corners[k]
            bx, by = corners[(k + 1) % count]
            if (ay <= scan_y < by) or (by <= scan_y < ay):
                crossings.append(ax + (scan_y - ay) / (by - ay) * (bx - ax))
        crossings.sort()
        for k in range(0, len(crossings) - 1, 2):
            first = max(0, math.ceil(crossings[k] - 0.5))
            last = min(width - 1, math.floor(crossings[k + 1] - 0.5))
            offset = row * width
            for column in range(first, last + 1):
                if pixels[offset + column] > value:
                    pixels[offset + column] = value


def rasterize_layer(layer: dict, meta: MapMeta, width: int, height: int) -> GrayImage:
    """Bir katmanin bolgelerini harita boyutunda maske goruntusune cevirir.

    Args:
        layer: Denetlenmis katman.
        meta: Harita metadatasi.
        width: Genislik [hucre].
        height: Yukseklik [hucre].

    Returns:
        Maske goruntusu (bolge disi 255).
    """
    pixels = bytearray([MASK_BACKGROUND_PIXEL]) * (width * height)
    value = mask_pixel(layer['mask_value'])
    for zone in layer['zones']:
        fill_polygon(pixels, width, height, _polygon_to_cells(zone['polygon'], meta, height),
                     value)
    return GrayImage(width, height, bytes(pixels))


def mask_meta(meta: MapMeta) -> MapMeta:
    """Haritanin metadatasindan maske metadatasini uretir (scale kipi, 0/1 esikleri).

    Args:
        meta: Harita metadatasi.

    Returns:
        Maske metadatasi.
    """
    return MapMeta(resolution_m=meta.resolution_m, origin=list(meta.origin), mode='scale',
                   occupied_thresh=MASK_OCCUPIED_THRESH, free_thresh=MASK_FREE_THRESH)
