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

"""Navigasyon yigininin hangi dugumlerle acilacagina karar verir (ROS'suz).

navigation.launch.py bu modulu kullanir: kullanicinin istedigi bilesenler, kurulu ozel paketler ve
verilen maskelerden acilacak dugumleri, lifecycle listelerini ve costmap filtre listelerini
cikarir.
Kurulu olmayan ozel paket (agv_local_planner, agv_collision_monitor ...) uyariyla atlanir; boylece
launch, paketler faz faz yazilirken de calisir. Gorev yonetimi ve surec denetimi bu yiginin
disindadir: agv_manager bu launch'i cocuk surec olarak acar. Kaynak: DECISION_LOG K21, K22,
docs/ARAYUZ.md.
"""

import copy
from dataclasses import dataclass, field
from typing import Dict, List, Set

COMPONENT_PACKAGES: Dict[str, str] = {
    'local_planner': 'agv_local_planner',
    'collision_monitor': 'agv_collision_monitor',
    'motion_health': 'agv_motion_health',
    'recovery': 'agv_recovery',
}
"""Launch bileseni -> o bileseni saglayan paket."""

LOCALIZATION_NODES = ['map_server', 'amcl']
KEEPOUT_NODES = ['keepout_filter_mask_server', 'keepout_costmap_filter_info_server']
SPEED_NODES = ['speed_filter_mask_server', 'speed_costmap_filter_info_server',
               'slow_cost_filter_info_server']
COSTMAP_KEYS = (('global_costmap', 'global_costmap'), ('local_costmap', 'local_costmap'))


@dataclass
class StackLayout:
    """Acilacak bilesenler, lifecycle listeleri ve atlanan bilesenlerin nedenleri.

    Attributes:
        enabled: Bilesen adi -> acilacak mi.
        lifecycle: Lifecycle yoneticisi adi -> yonettigi dugumler (bos liste = yonetici acilmaz).
        warnings: Kullaniciya gosterilecek atlama nedenleri.
    """

    enabled: Dict[str, bool]
    lifecycle: Dict[str, List[str]]
    warnings: List[str] = field(default_factory=list)


def select_components(requested: Dict[str, bool], installed: Set[str]) -> StackLayout:
    """Istenen ve kurulu olan bilesenlerden yigin duzenini cikarir; maskeler ayrica eklenir.

    controller_server yalniz yerel planlayici eklentisi kuruluysa acilir, cunku FollowPath
    eklentisi yuklenemezse controller_server configure asamasinda duser ve tum navigasyon
    grubunu durdurur.

    Args:
        requested: Bilesen adi -> launch argumani (COMPONENT_PACKAGES anahtarlari).
        installed: Kurulu bulunan paket adlari.

    Returns:
        Bilesenleri ve navigasyon ile lokalizasyon lifecycle listelerini iceren duzen.
    """
    enabled: Dict[str, bool] = {}
    warnings: List[str] = []
    for component, package in COMPONENT_PACKAGES.items():
        wanted = requested.get(component, False)
        present = package in installed
        enabled[component] = wanted and present
        if wanted and not present:
            warnings.append(f'{package} kurulu degil, {component} atlandi')
    if not enabled['local_planner']:
        warnings.append('controller_server acilmadi: FollowPath eklentisi (agv_local_planner) yok')
    navigation = ['planner_server']
    if enabled['local_planner']:
        navigation.append('controller_server')
    if enabled['collision_monitor']:
        navigation.append('agv_collision_monitor')
    if enabled['recovery']:
        navigation.append('agv_recovery')
    lifecycle = {
        'lifecycle_manager_localization': list(LOCALIZATION_NODES),
        'lifecycle_manager_navigation': navigation,
        'lifecycle_manager_filters': [],
    }
    return StackLayout(enabled=enabled, lifecycle=lifecycle, warnings=warnings)


def filter_nodes(has_keepout_mask: bool, has_speed_mask: bool) -> List[str]:
    """Maskesi verilen filtrelerin sunucu dugumlerini dondurur.

    Args:
        has_keepout_mask: keepout_mask argumani dolu mu.
        has_speed_mask: speed_mask argumani dolu mu.

    Returns:
        lifecycle_manager_filters'in yonetecegi dugumler (bos olabilir).
    """
    nodes: List[str] = []
    if has_keepout_mask:
        nodes += KEEPOUT_NODES
    if has_speed_mask:
        nodes += SPEED_NODES
    return nodes


def apply_layout(params: dict, layout: StackLayout,
                 has_keepout_mask: bool, has_speed_mask: bool) -> dict:
    """Parametre agacini duzene uyarlar; girdiyi degistirmez.

    Lifecycle node_names listeleri duzenden yazilir. Maskesi olmayan filtre, costmap'in filters
    listesinden cikarilir: filtre bilgi konusu hic gelmezse filtre bosuna bekler ve uyari basar.

    Args:
        params: nav2_params.yaml'in okunmus hali.
        layout: select_components cikisi.
        has_keepout_mask: keepout maskesi verildi mi.
        has_speed_mask: hiz maskesi verildi mi.

    Returns:
        Uyarlanmis yeni parametre agaci.
    """
    result = copy.deepcopy(params)
    lifecycle = dict(layout.lifecycle)
    lifecycle['lifecycle_manager_filters'] = filter_nodes(has_keepout_mask, has_speed_mask)
    for manager, nodes in lifecycle.items():
        _set_or_drop_list(result[manager]['ros__parameters'], 'node_names', nodes)
    removed = set()
    if not has_keepout_mask:
        removed.update(('keepout_filter', 'keepout_inflation'))
    if not has_speed_mask:
        removed.update(('speed_filter', 'slow_cost_filter'))
    for outer, inner in COSTMAP_KEYS:
        costmap = result[outer][inner]['ros__parameters']
        kept = [name for name in costmap.get('filters', []) if name not in removed]
        _set_or_drop_list(costmap, 'filters', kept)
    return result


def _set_or_drop_list(section: dict, key: str, values: List[str]) -> None:
    """Listeyi yazar; liste bossa anahtari siler.

    rcl parametre ayristiricisi bos YAML listesinin tipini cikaramaz ve dosyanin tamamini reddeder;
    bu yuzden bos liste dosyaya hic yazilmaz (Nav2 varsayilani zaten bos listedir).

    Args:
        section: ros__parameters sozlugu.
        key: Liste parametresinin adi.
        values: Yazilacak degerler.
    """
    if values:
        section[key] = values
    else:
        section.pop(key, None)
