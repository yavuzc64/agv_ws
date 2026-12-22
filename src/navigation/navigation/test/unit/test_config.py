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

"""Nav2 ve ozel dugum ayar dosyalarinin tutarliligini denetler (ROS gerekmez)."""

from pathlib import Path

from navigation.core.stack_layout import (
    COMPONENT_PACKAGES, KEEPOUT_NODES, LOCALIZATION_NODES, SPEED_NODES)
import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
CONFIG = PACKAGE_ROOT / 'config'
LIFECYCLE_MANAGERS = ('lifecycle_manager_localization', 'lifecycle_manager_filters',
                      'lifecycle_manager_navigation')
COSTMAPS = (('global_costmap', 'global_costmap'), ('local_costmap', 'local_costmap'))
PLANNING_FOOTPRINT = '[[0.35, 0.35], [0.35, -0.35], [-0.35, -0.35], [-0.35, 0.35]]'
UNUSED_NAV2_NODES = ('bt_navigator', 'behavior_server', 'velocity_smoother', 'smoother_server',
                     'waypoint_follower', 'collision_monitor')


def _load(name: str) -> dict:
    """Config klasorundeki bir YAML dosyasini okur."""
    return yaml.safe_load((CONFIG / name).read_text())


def _parameters(params: dict, node_name: str) -> dict:
    """Bir dugumun ros__parameters sozlugunu dondurur."""
    return params[node_name]['ros__parameters']


def _costmap(params: dict, outer: str, inner: str) -> dict:
    """Ic ice costmap dugumunun parametrelerini dondurur."""
    return params[outer][inner]['ros__parameters']


def test_every_managed_node_has_a_parameter_section() -> None:
    """Lifecycle yoneticilerinin yonettigi Nav2 dugumlerinin parametre bolumu vardir."""
    params = _load('nav2_params.yaml')
    custom = {'agv_collision_monitor', 'agv_recovery'}
    for manager in LIFECYCLE_MANAGERS:
        for node_name in _parameters(params, manager)['node_names']:
            assert node_name in params or node_name in custom, f'{node_name} icin bolum yok'


def test_lifecycle_lists_match_launch_layout() -> None:
    """Nav2 YAML'indaki tam listeler stack_layout'taki dugum adlariyla aynidir."""
    params = _load('nav2_params.yaml')
    assert (_parameters(params, 'lifecycle_manager_localization')['node_names']
            == LOCALIZATION_NODES)
    assert (_parameters(params, 'lifecycle_manager_filters')['node_names']
            == KEEPOUT_NODES + SPEED_NODES)
    assert _parameters(params, 'lifecycle_manager_navigation')['node_names'] == [
        'planner_server', 'controller_server', 'agv_collision_monitor', 'agv_recovery']


def test_each_node_is_managed_by_exactly_one_group() -> None:
    """Hicbir dugum iki grupta birden yer almaz; gruplar birbirini dusurmez."""
    params = _load('nav2_params.yaml')
    names = [n for m in LIFECYCLE_MANAGERS for n in _parameters(params, m)['node_names']]
    assert len(names) == len(set(names))


def test_unused_nav2_nodes_are_not_configured() -> None:
    """K21: BT, behavior_server, velocity_smoother ve Nav2 collision_monitor kullanilmaz."""
    params = _load('nav2_params.yaml')
    for name in UNUSED_NAV2_NODES:
        assert name not in params


def test_costmaps_have_no_live_obstacle_layer() -> None:
    """K21: canli engel monitorun isidir; local costmap'te statik harita da yok."""
    params = _load('nav2_params.yaml')
    assert _costmap(params, 'global_costmap', 'global_costmap')['plugins'] == [
        'static_layer', 'inflation_layer']
    assert _costmap(params, 'local_costmap', 'local_costmap')['plugins'] == ['inflation_layer']
    for outer, inner in COSTMAPS:
        costmap = _costmap(params, outer, inner)
        for name in costmap['plugins'] + costmap['filters']:
            assert 'Obstacle' not in costmap[name]['plugin']
            assert 'Voxel' not in costmap[name]['plugin']


def test_footprint_is_the_planning_square() -> None:
    """Planlayici 0.70 x 0.70 govdeyle planlar; local costmap bolgeye sinirli giris birakir."""
    params = _load('nav2_params.yaml')
    for outer, inner in COSTMAPS:
        costmap = _costmap(params, outer, inner)
        assert costmap['robot_base_frame'] == 'base_link'
        assert costmap['inflation_layer']['inflation_radius'] > 0.35 * 2 ** 0.5
    planning = _costmap(params, 'global_costmap', 'global_costmap')['footprint']
    assert planning == PLANNING_FOOTPRINT
    local = yaml.safe_load(_costmap(params, 'local_costmap', 'local_costmap')['footprint'])
    half = {abs(value) for corner in local for value in corner}
    # Giris payi 0 - 0.15 m: daha fazlasi gercek govdeyi yasak bolgeye belirgin sokar.
    assert len(half) == 1 and 0.20 <= half.pop() <= 0.35


def test_filter_topics_are_consistent() -> None:
    """Costmap filtreleri, bilgi sunuculari ve maske sunuculari ayni konulari kullanir."""
    params = _load('nav2_params.yaml')
    for prefix, filter_type in (('keepout', 0), ('speed', 1)):
        info = _parameters(params, f'{prefix}_costmap_filter_info_server')
        mask = _parameters(params, f'{prefix}_filter_mask_server')
        assert info['type'] == filter_type
        assert info['mask_topic'] == mask['topic_name']
        assert _costmap(params, 'global_costmap', 'global_costmap')[
            f'{prefix}_filter']['filter_info_topic'] == info['filter_info_topic']
    local = _costmap(params, 'local_costmap', 'local_costmap')
    assert local['filters'] == ['keepout_filter']
    # Yavas bolge maliyeti hiz maskesini keepout tipiyle yalniz global costmap'te okur.
    slow = _parameters(params, 'slow_cost_filter_info_server')
    speed_mask = _parameters(params, 'speed_filter_mask_server')
    assert slow['type'] == 0 and slow['mask_topic'] == speed_mask['topic_name']
    assert (slow['base'], slow['multiplier']) == (0.0, 1.0)
    main = _costmap(params, 'global_costmap', 'global_costmap')
    assert main['slow_cost_filter']['filter_info_topic'] == slow['filter_info_topic']
    assert 'slow_cost_filter' in main['filters']
    # Yasak hucreler filtreden sonra sisirilir; yoksa yol sinira bitisik cizilir.
    filters = main['filters']
    assert filters.index('keepout_inflation') == filters.index('keepout_filter') + 1
    assert main['keepout_inflation'] == main['inflation_layer']
    speed = _costmap(params, 'global_costmap', 'global_costmap')['speed_filter']
    assert speed['speed_limit_topic'] == _parameters(params, 'controller_server')[
        'speed_limit_topic']


def test_command_chain_is_twist() -> None:
    """K21: controller_server Twist yayinlar (surucu ve twist_mux Twist bekler)."""
    params = _load('nav2_params.yaml')
    controller = _parameters(params, 'controller_server')
    assert controller['enable_stamped_cmd_vel'] is False
    assert controller['odom_topic'] == '/odometry/filtered'
    assert controller['controller_plugins'] == ['FollowPath', 'ElevatorApproach']


def test_lifecycle_managers_do_not_wait_for_respawn() -> None:
    """K22: coken dugumu agv_manager yeniden baslatir; lifecycle yoneticisi beklemez."""
    params = _load('nav2_params.yaml')
    for manager in LIFECYCLE_MANAGERS:
        assert _parameters(params, manager)['attempt_respawn_reconnection'] is False


def test_every_controller_profile_names_the_plugin() -> None:
    """local_planner.yaml her profil icin eklentiyi ve hiz maskesi konularini tanimlar."""
    profiles = _parameters(_load('local_planner.yaml'), 'controller_server')
    nav2 = _load('nav2_params.yaml')
    speed_info = _parameters(nav2, 'speed_costmap_filter_info_server')
    assert sorted(profiles) == sorted(_parameters(nav2, 'controller_server')['controller_plugins'])
    for profile in profiles.values():
        assert profile['plugin'] == 'agv_local_planner::AgvController'
        assert profile['speed_mask_topic'] == speed_info['mask_topic']
        assert profile['speed_filter_info_topic'] == speed_info['filter_info_topic']


def test_every_goal_checker_is_configured() -> None:
    """controller_server'in listeledigi her hedef denetleyicinin parametre bolumu vardir."""
    controller = _parameters(_load('nav2_params.yaml'), 'controller_server')
    for name in controller['goal_checker_plugins'] + controller['progress_checker_plugins']:
        assert 'plugin' in controller[name]
    assert (controller['precise_goal_checker']['xy_goal_tolerance']
            < controller['general_goal_checker']['xy_goal_tolerance'])


def test_custom_configs_agree_on_the_command_chain() -> None:
    """Monitor, kurtarma ve controller ayni komut konularinda bulusur."""
    monitor = _parameters(_load('collision_monitor.yaml'), 'agv_collision_monitor')
    recovery = _parameters(_load('recovery.yaml'), 'agv_recovery')
    assert monitor['cmd_vel_in_topic'] == '/cmd_vel_nav'
    assert monitor['recovery_cmd_vel_in_topic'] == recovery['cmd_vel_out_topic']
    assert recovery['monitor_state_topic'] == monitor['state_topic']


def test_each_custom_component_has_a_config_section() -> None:
    """Her ozel paketin config dosyasinda paket adiyla ayni dugum bolumu vardir."""
    files = {'collision_monitor': 'collision_monitor.yaml', 'motion_health': 'motion_health.yaml',
             'recovery': 'recovery.yaml'}
    for component, file_name in files.items():
        assert COMPONENT_PACKAGES[component] in _load(file_name)


def test_detour_planner_mirrors_the_main_stack() -> None:
    """Dolasma costmap'i ana global costmap'le ayni ayak izi, sisirme ve planlayiciyi kullanir."""
    main = _load('nav2_params.yaml')
    detour = _load('detour.yaml')['detour']
    main_costmap = _costmap(main, 'global_costmap', 'global_costmap')
    detour_costmap = detour['global_costmap']['global_costmap']['ros__parameters']
    for key in ('footprint', 'resolution', 'global_frame', 'robot_base_frame'):
        assert detour_costmap[key] == main_costmap[key]
    assert detour_costmap['inflation_layer'] == main_costmap['inflation_layer']
    assert (detour_costmap['keepout_filter']['filter_info_topic']
            == main_costmap['keepout_filter']['filter_info_topic'])
    assert detour_costmap['slow_cost_filter'] == main_costmap['slow_cost_filter']
    assert detour_costmap['keepout_inflation'] == main_costmap['keepout_inflation']
    assert detour_costmap['static_layer']['map_topic'] == '/map'
    assert 'ObstacleLayer' in detour_costmap['obstacle_layer']['plugin']
    # Ters lidarda noktalar z=-0'a duser; katman siniri 0.0 kalirsa engelin bir yani gorulmez.
    assert detour_costmap['obstacle_layer']['min_obstacle_height'] < 0.0
    assert detour_costmap['footprint_padding'] > 0.0   # monitorun yan payina yer birakir
    main_planner = _parameters(main, 'planner_server')
    detour_planner = detour['detour_planner']['ros__parameters']
    assert detour_planner['planner_plugins'] == main_planner['planner_plugins']
    for name in main_planner['planner_plugins']:
        assert detour_planner[name] == main_planner[name]
