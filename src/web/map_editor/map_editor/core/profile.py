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

"""Robot / Nav2 profili: Nav2 param dosyasindan tarayicinin anlayacagi ham alanlari cikarir.

Yalnizca okur ve ayiklar; turetilen degerler (inscribed vb.) tarayicida hesaplanir.
Dosyada olmayan alan None kalir, varsayilan deger uydurulmaz.
"""

from datetime import datetime, timezone
import math
from pathlib import Path

from map_editor.core.map_files import write_yaml_atomic
import yaml

PROFILE_FILE_NAME = 'robot_profile.yaml'
RAW_FIELDS = (
    'footprint', 'robot_radius', 'inflation_radius', 'cost_scaling_factor',
    'track_unknown_space', 'unknown_cost_value', 'lethal_cost_threshold', 'allow_unknown',
)
BOOL_FIELDS = ('track_unknown_space', 'allow_unknown')
NUMBER_FIELDS = (
    'robot_radius', 'inflation_radius', 'cost_scaling_factor', 'unknown_cost_value',
    'lethal_cost_threshold')


class ProfileError(ValueError):
    """Param dosyasi veya profil gecersizse atilir; mesaj kullaniciya gosterilebilir."""


def empty_raw() -> dict:
    """Tum alanlari None olan ham profili verir.

    Returns:
        Alan adi -> None sozlugu.
    """
    return {name: None for name in RAW_FIELDS}


def _number(value: object) -> float | None:
    """Sonlu sayiyi float yapar; sayi degilse None verir.

    Args:
        value: Denetlenecek deger.

    Returns:
        Sayi veya None.
    """
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value) if math.isfinite(value) else None


def _parse_footprint(value: object) -> list[list[float]] | None:
    """Footprint'i [[x, y], ...] listesine cevirir.

    Nav2 footprint'i metin ("[[0.3, 0.3], ...]") veya liste olarak verilebilir.

    Args:
        value: YAML'dan gelen deger.

    Returns:
        En az 3 koseli liste; cozulemezse None.
    """
    if isinstance(value, str):
        try:
            value = yaml.safe_load(value)
        except yaml.YAMLError:
            return None
    if not isinstance(value, list) or len(value) < 3:
        return None
    points = []
    for point in value:
        if not isinstance(point, list) or len(point) != 2:
            return None
        x, y = _number(point[0]), _number(point[1])
        if x is None or y is None:
            return None
        points.append([x, y])
    return points


def _layer_params(params: dict, plugin_suffix: str) -> dict:
    """Costmap eklenti listesinde belirtilen turdeki ilk katmanin parametrelerini verir.

    Args:
        params: Costmap ros__parameters sozlugu.
        plugin_suffix: Eklenti sinifi soneki (ornek: InflationLayer).

    Returns:
        Katman parametreleri; yoksa bos sozluk.
    """
    for name in params.get('plugins') or []:
        layer = params.get(name)
        if isinstance(layer, dict) and str(layer.get('plugin', '')).endswith(plugin_suffix):
            return layer
    return {}


def _ros_params(document: dict, node_name: str, group: str | None = None) -> dict:
    """Nav2 YAML'inda <node>[.<group>].ros__parameters sozlugunu verir.

    Args:
        document: Cozulmus YAML.
        node_name: Ust duzey dugum adi.
        group: Ic ice dugum adi (costmap icin ayni ad tekrar eder).

    Returns:
        Parametre sozlugu; yoksa bos.
    """
    node = document.get(node_name)
    if group is not None and isinstance(node, dict):
        node = node.get(group)
    params = node.get('ros__parameters') if isinstance(node, dict) else None
    return params if isinstance(params, dict) else {}


def _planner_allow_unknown(document: dict) -> bool | None:
    """Ilk planner eklentisinin allow_unknown degerini verir.

    Args:
        document: Cozulmus YAML.

    Returns:
        Mantiksal deger; bulunamazsa None.
    """
    params = _ros_params(document, 'planner_server')
    for name in params.get('planner_plugins') or []:
        plugin = params.get(name)
        if isinstance(plugin, dict) and isinstance(plugin.get('allow_unknown'), bool):
            return plugin['allow_unknown']
    return None


def parse_nav2_params(text: str) -> dict:
    """Nav2 param dosyasi metninden ham robot profilini cikarir.

    Global costmap esas alinir. Dogrulanmasi gereken adlar (Jazzy dokumani): footprint,
    robot_radius, inflation_radius, cost_scaling_factor, track_unknown_space, allow_unknown,
    unknown_cost_value ve lethal_cost_threshold (StaticLayer).

    Args:
        text: YAML dosya icerigi.

    Returns:
        RAW_FIELDS anahtarli sozluk; bulunamayan alan None.

    Raises:
        ProfileError: YAML okunamazsa veya global_costmap yoksa.
    """
    try:
        document = yaml.safe_load(text)
    except yaml.YAMLError as error:
        raise ProfileError('YAML okunamadi') from error
    if not isinstance(document, dict):
        raise ProfileError('YAML bir sozluk olmali')
    costmap = _ros_params(document, 'global_costmap', 'global_costmap')
    if not costmap:
        raise ProfileError('global_costmap.global_costmap.ros__parameters bulunamadi')
    raw = empty_raw()
    raw['footprint'] = _parse_footprint(costmap.get('footprint'))
    raw['robot_radius'] = _number(costmap.get('robot_radius'))
    inflation = _layer_params(costmap, 'InflationLayer')
    raw['inflation_radius'] = _number(inflation.get('inflation_radius'))
    raw['cost_scaling_factor'] = _number(inflation.get('cost_scaling_factor'))
    if isinstance(costmap.get('track_unknown_space'), bool):
        raw['track_unknown_space'] = costmap['track_unknown_space']
    static = _layer_params(costmap, 'StaticLayer')
    raw['unknown_cost_value'] = _number(static.get('unknown_cost_value'))
    raw['lethal_cost_threshold'] = _number(static.get('lethal_cost_threshold'))
    raw['allow_unknown'] = _planner_allow_unknown(document)
    return raw


def validate_raw(data: object) -> dict:
    """Tarayicidan gelen ham profili denetler ve temiz bir kopya verir.

    Args:
        data: Ham profil sozlugu.

    Returns:
        Yalniz bilinen alanlari iceren, tipleri dogrulanmis sozluk.

    Raises:
        ProfileError: Alan tipi yanlissa.
    """
    if not isinstance(data, dict):
        raise ProfileError('profil bir nesne olmali')
    raw = empty_raw()
    for name in RAW_FIELDS:
        value = data.get(name)
        if value is None:
            continue
        if name == 'footprint':
            raw[name] = _parse_footprint(value)
            if raw[name] is None:
                raise ProfileError('footprint en az 3 [x, y] kosesi icermeli')
        elif name in BOOL_FIELDS:
            if not isinstance(value, bool):
                raise ProfileError('%s mantiksal olmali' % name)
            raw[name] = value
        else:
            raw[name] = _number(value)
            if raw[name] is None:
                raise ProfileError('%s sayi olmali' % name)
    return raw


def load_profile(config_dir: Path, nav2_params_file: str) -> dict:
    """Etkin profili verir: elle kaydedilen varsa o, yoksa param dosyasi, yoksa bos.

    Args:
        config_dir: Editor ayar klasoru (robot_profile.yaml burada durur).
        nav2_params_file: Param dosyasi yolu; bos olabilir.

    Returns:
        raw, source (manual, nav2_params veya none) ve nav2_params_file alanlari.
    """
    saved_path = Path(config_dir) / PROFILE_FILE_NAME
    if saved_path.is_file():
        saved = yaml.safe_load(saved_path.read_text(encoding='utf-8')) or {}
        return {'raw': validate_raw(saved.get('raw')), 'source': 'manual',
                'saved': saved.get('saved'), 'nav2_params_file': nav2_params_file}
    if nav2_params_file:
        path = Path(nav2_params_file).expanduser()
        if path.is_file():
            return {'raw': parse_nav2_params(path.read_text(encoding='utf-8')),
                    'source': 'nav2_params', 'nav2_params_file': str(path)}
    return {'raw': empty_raw(), 'source': 'none', 'nav2_params_file': nav2_params_file}


def save_profile(config_dir: Path, raw: dict) -> dict:
    """Elle girilen veya duzeltilen profili atomik olarak kaydeder.

    Args:
        config_dir: Editor ayar klasoru.
        raw: Denetlenmis ham profil.

    Returns:
        Kaydedilen belge.
    """
    saved = datetime.now(timezone.utc).replace(microsecond=0).isoformat()
    document = {'saved': saved, 'raw': validate_raw(raw)}
    write_yaml_atomic(Path(config_dir) / PROFILE_FILE_NAME, document)
    return document
