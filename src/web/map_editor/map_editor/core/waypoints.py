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

"""Isimli hedef ve ara nokta listesi: dogrulama ve normallestirme.

Her nokta map cercevesinde bir duzlem pozudur ve geometry_msgs/PoseStamped'in pose
alani ile ayni duzende saklanir (position x/y/z, orientation x/y/z/w kuaterniyon);
navigasyon tarafi kayittan dogrudan PoseStamped uretebilir. Duzlemsel robot icin yalnizca
z ekseni etrafinda donus tutulur: orientation x ve y her zaman 0'dir.
"""

import math
import re

WAYPOINTS_VERSION = 1
WAYPOINT_ID_PATTERN = re.compile(r'^[a-z0-9][a-z0-9_]{0,47}$')
WAYPOINT_TYPES = ('goal', 'via')
MAX_WAYPOINTS = 500
MAX_NAME_LENGTH = 120
MAX_PROPERTIES = 50
# Konum [m] ve kuaterniyon bileseni bu kadar ondalikla saklanir; YAML okunur kalir,
# yon hatasi 1e-6 rad'in cok altindadir.
COORDINATE_DECIMALS = 4
QUATERNION_DECIMALS = 6
# Bu normun altindaki kuaterniyon yon tasimaz sayilir.
MIN_QUATERNION_NORM = 1e-6


class WaypointError(ValueError):
    """Nokta belgesi gecersiz oldugunda atilir; mesaj kullaniciya gosterilebilir."""


def empty_waypoints() -> dict:
    """Bos nokta belgesini verir.

    Returns:
        Noktasiz belge.
    """
    return {'version': WAYPOINTS_VERSION, 'frame_id': 'map', 'waypoints': []}


def _is_number(value) -> bool:
    """Degerin sonlu bir sayi (mantiksal degil) olup olmadigini soyler.

    Args:
        value: Denetlenecek deger.

    Returns:
        Sonlu sayi ise True.
    """
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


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
        raise WaypointError(
            'ozellikler en fazla %d anahtarli bir sozluk olmali' % MAX_PROPERTIES)
    result = {}
    for key, item in value.items():
        if not isinstance(key, str) or not key.strip():
            raise WaypointError('ozellik anahtari bos olamaz')
        if item is not None and not isinstance(item, (str, int, float, bool)):
            raise WaypointError('ozellik degeri metin, sayi veya mantiksal olmali: %s' % key)
        if isinstance(item, float) and not math.isfinite(item):
            raise WaypointError('ozellik degeri sonlu olmali: %s' % key)
        result[key.strip()[:MAX_NAME_LENGTH]] = item
    return result


def _check_pose(value, waypoint_id: str) -> dict:
    """Pozu denetler; yonu z ekseni etrafinda birim kuaterniyona normallestirir.

    Args:
        value: Gelen pose sozlugu (position ve orientation).
        waypoint_id: Hata mesajlari icin nokta kimligi.

    Returns:
        Normallestirilmis pose.
    """
    if not isinstance(value, dict):
        raise WaypointError('pose nesne olmali (%s)' % waypoint_id)
    position = value.get('position')
    orientation = value.get('orientation')
    if not isinstance(position, dict) or not all(
            _is_number(position.get(axis)) for axis in ('x', 'y')):
        raise WaypointError('position x ve y sonlu sayi olmali (%s)' % waypoint_id)
    if not isinstance(orientation, dict) or not all(
            _is_number(orientation.get(axis)) for axis in ('z', 'w')):
        raise WaypointError('orientation z ve w sonlu sayi olmali (%s)' % waypoint_id)
    norm = math.hypot(orientation['z'], orientation['w'])
    if norm < MIN_QUATERNION_NORM:
        raise WaypointError('orientation sifir olamaz (%s)' % waypoint_id)
    z_component = orientation['z'] / norm
    w_component = orientation['w'] / norm
    if w_component < 0.0:
        # q ve -q ayni donustur; w >= 0 secimi kaydi tekil yapar.
        z_component, w_component = -z_component, -w_component
    return {
        'position': {'x': round(float(position['x']), COORDINATE_DECIMALS),
                     'y': round(float(position['y']), COORDINATE_DECIMALS),
                     'z': 0.0},
        'orientation': {'x': 0.0, 'y': 0.0,
                        'z': round(z_component, QUATERNION_DECIMALS),
                        'w': round(w_component, QUATERNION_DECIMALS)},
    }


def _check_waypoint(value) -> dict:
    """Tek bir noktayi denetler.

    Args:
        value: Gelen nokta.

    Returns:
        Denetlenmis nokta.
    """
    if not isinstance(value, dict):
        raise WaypointError('nokta nesne olmali')
    waypoint_id = value.get('id')
    if not isinstance(waypoint_id, str) or not WAYPOINT_ID_PATTERN.match(waypoint_id):
        raise WaypointError('nokta kimligi kucuk harf, rakam ve _ icermeli: %r' % waypoint_id)
    kind = value.get('type', 'goal')
    if kind not in WAYPOINT_TYPES:
        raise WaypointError('nokta turu goal veya via olmali (%s)' % waypoint_id)
    return {
        'id': waypoint_id,
        'name': str(value.get('name') or '')[:MAX_NAME_LENGTH],
        'type': kind,
        'pose': _check_pose(value.get('pose'), waypoint_id),
        'properties': _check_properties(value.get('properties')),
    }


def validate_waypoints(document) -> dict:
    """Nokta belgesini denetler ve normallestirir.

    Args:
        document: Arayuzden gelen veya diskten okunan belge; None bos belge sayilir.

    Returns:
        Normallestirilmis belge.

    Raises:
        WaypointError: Belge gecersizse.
    """
    if document is None:
        return empty_waypoints()
    if not isinstance(document, dict):
        raise WaypointError('nokta belgesi nesne olmali')
    items = document.get('waypoints', [])
    if not isinstance(items, list) or len(items) > MAX_WAYPOINTS:
        raise WaypointError('en fazla %d nokta olabilir' % MAX_WAYPOINTS)
    checked = [_check_waypoint(item) for item in items]
    ids = [item['id'] for item in checked]
    if len(set(ids)) != len(ids):
        raise WaypointError('nokta kimlikleri benzersiz olmali')
    return {'version': WAYPOINTS_VERSION, 'frame_id': 'map', 'waypoints': checked}
