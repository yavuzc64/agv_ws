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

"""Navigasyon yigini: Nav2 (harita, AMCL, planlayici, controller, filtreler) + ozel dugumler.

Yalniz navigasyon acilir; surucu, sensorler, EKF ve twist_mux bu launch'ta YOKTUR. Sahada bu
launch'i agv_manager cocuk surec olarak acar ve denetler (bringup/launch/autonomy.launch.py);
coken dugumu yeniden baslatmak manager'in isidir, bu yuzden burada respawn yoktur.
Beklenen girdiler: /scan, /odometry/filtered, odom -> base_link. Komut zinciri (Twist):
controller_server -> /cmd_vel_nav -> agv_collision_monitor -> /cmd_vel_auto -> twist_mux.
Monitor yoksa /cmd_vel_nav kimseye ulasmaz: robot otonom HAREKET ETMEZ (bilerek).

    ros2 launch navigation navigation.launch.py map_id:=deneme_4_temiz
    ros2 launch navigation navigation.launch.py map_id:=... maps_root:=/baska/maps/nav
    ros2 launch navigation navigation.launch.py local_planner:=false     # yalniz planlayici
    ros2 launch navigation navigation.launch.py use_sim_time:=true      # bag oynatirken

Ozel paketler (agv_local_planner, agv_collision_monitor, agv_motion_health, agv_recovery)
kurulu degilse uyari basilir ve atlanir; karar navigation/core/stack_layout.py'dedir.
Uc lifecycle grubu ayridir: lokalizasyon, filtreler, navigasyon. Dugumler ayri sureclerde
calisir. Arayuz: docs/ARAYUZ.md.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from navigation.core.map_bundle import BundleError, load_bundle
from navigation.core.stack_layout import (
    apply_layout, COMPONENT_PACKAGES, filter_nodes, select_components)
import yaml

REAL_ROBOT_DOMAIN = '42'
DEFAULT_MAPS_ROOT = '~/agv_ws/maps/nav'
DEFAULT_MAP_ID = 'deneme_4_temiz'
NAV_CMD_VEL_TOPIC = '/cmd_vel_nav'
NAVIGATION_MANAGER = 'lifecycle_manager_navigation'
CUSTOM_CONFIGS = {
    'local_planner': 'local_planner.yaml',
    'collision_monitor': 'collision_monitor.yaml',
    'motion_health': 'motion_health.yaml',
    'recovery': 'recovery.yaml',
}


def _is_installed(package: str) -> bool:
    """Paketin ament dizininde kurulu olup olmadigini dondurur.

    Args:
        package: Paket adi.

    Returns:
        Kuruluysa True.
    """
    try:
        get_package_share_directory(package)
    except PackageNotFoundError:
        return False
    return True


def _is_true(context, name: str) -> bool:
    """Bir launch argumaninin dogru (true) olup olmadigini dondurur.

    Args:
        context: Launch baglami.
        name: Arguman adi.

    Returns:
        Arguman 'true' ise True.
    """
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def _write_resolved_params(params: dict) -> str:
    """Uyarlanmis Nav2 parametrelerini gecici bir YAML dosyasina yazar.

    Args:
        params: Uyarlanmis parametre agaci.

    Returns:
        Dosya yolu.
    """
    with tempfile.NamedTemporaryFile(
            mode='w', prefix='agv_nav2_params_', suffix='.yaml', delete=False) as handle:
        yaml.safe_dump(params, handle, sort_keys=False)
        return handle.name


def _node(package: str, executable: str, name: str, parameters: list,
          remappings=None) -> Node:
    """Ortak ayarlarla (ekran ciktisi) bir dugum olusturur.

    Args:
        package: Paket.
        executable: Calistirilabilir ad.
        name: Dugum adi (parametre dosyasindaki anahtar).
        parameters: Parametre dosyalari ve ezmeler.
        remappings: Konu yonlendirmeleri (yoksa bos).

    Returns:
        Launch dugumu.
    """
    return Node(
        package=package, executable=executable, name=name, output='screen',
        parameters=parameters, remappings=remappings or [])


def _custom_params(context, component: str, sim_time: dict) -> list:
    """Ozel bir bilesenin parametre dosyasi ve zaman ayarini dondurur.

    Args:
        context: Launch baglami.
        component: Bilesen adi (CUSTOM_CONFIGS anahtari).
        sim_time: use_sim_time ezmesi.

    Returns:
        Dugum parametre listesi.
    """
    return [LaunchConfiguration(f'{component}_params').perform(context), sim_time]


def _body_size() -> dict:
    """Gercek govde olcusunu tek kaynagindan (description/config/robot.yaml) okur.

    Returns:
        agv_collision_monitor ve agv_recovery icin govde boyu, eni ve sekizgen kenarlari [m].
    """
    robot_file = os.path.join(get_package_share_directory('description'), 'config', 'robot.yaml')
    with open(robot_file) as handle:
        geometry = yaml.safe_load(handle)['geometry']
    return {key: float(geometry[key])
            for key in ('body_length', 'body_width', 'front_edge_length', 'side_edge_length')}


def _track_width() -> dict:
    """Etkin iz genisligini robot.yaml'dan okur (agv_recovery tek teker testi, R6).

    Returns:
        track_width [m].
    """
    robot_file = os.path.join(get_package_share_directory('description'), 'config', 'robot.yaml')
    with open(robot_file) as handle:
        return {'track_width': float(yaml.safe_load(handle)['geometry']['track_width'])}


def _launch_stack(context) -> list:
    """Kurulu paketlere ve argumanlara gore dugumleri ve lifecycle yoneticilerini kurar.

    Args:
        context: Launch baglami.

    Returns:
        Uyari ve dugum eylemleri.
    """
    actions = []
    domain = os.environ.get('ROS_DOMAIN_ID')
    if domain != REAL_ROBOT_DOMAIN:
        actions.append(LogInfo(
            msg=f'UYARI: ROS_DOMAIN_ID={domain}, gercek robot icin {REAL_ROBOT_DOMAIN} olmali.'))
    requested = {component: _is_true(context, component) for component in COMPONENT_PACKAGES}
    installed = {pkg for pkg in COMPONENT_PACKAGES.values() if _is_installed(pkg)}
    layout = select_components(requested, installed)
    try:
        bundle = load_bundle(LaunchConfiguration('maps_root').perform(context),
                             LaunchConfiguration('map_id').perform(context))
    except BundleError as error:
        return actions + [LogInfo(msg=f'HATA: harita paketi yuklenemedi: {error}'),
                          EmitEvent(event=Shutdown(reason='harita paketi yuklenemedi'))]
    keepout_mask, speed_mask = bundle.keepout_yaml, bundle.speed_yaml
    actions.append(LogInfo(msg=f'harita paketi: {bundle.map_key} (kat {bundle.floor})'))
    with open(LaunchConfiguration('params_file').perform(context)) as handle:
        params = yaml.safe_load(handle)
    resolved = _write_resolved_params(
        apply_layout(params, layout, bool(keepout_mask), bool(speed_mask)))
    for warning in layout.warnings:
        actions.append(LogInfo(msg=f'UYARI: {warning}'))

    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    actions += [
        _node('nav2_map_server', 'map_server', 'map_server',
              [resolved, {'yaml_filename': bundle.map_yaml}, sim_time]),
        _node('nav2_amcl', 'amcl', 'amcl', [resolved, sim_time]),
        _node('nav2_planner', 'planner_server', 'planner_server', [resolved, sim_time]),
    ]
    actions += _filter_actions(resolved, keepout_mask, speed_mask, sim_time)
    actions += _custom_actions(context, layout.enabled, resolved, sim_time)
    for manager_name, nodes in layout.lifecycle.items():
        if manager_name == 'lifecycle_manager_filters':
            nodes = filter_nodes(bool(keepout_mask), bool(speed_mask))
        if not nodes:
            continue
        # Navigasyon yoneticisini agv_manager poz gelince baslatir (navigation_autostart).
        autostart = 'navigation_autostart' if manager_name == NAVIGATION_MANAGER else 'autostart'
        actions.append(_node('nav2_lifecycle_manager', 'lifecycle_manager', manager_name,
                             [resolved, {'autostart': LaunchConfiguration(autostart),
                                         **sim_time}]))
    return actions


def _filter_actions(resolved: str, keepout_mask: str, speed_mask: str, sim_time: dict) -> list:
    """Maskesi verilen costmap filtreleri icin maske ve bilgi sunucularini olusturur.

    Args:
        resolved: Uyarlanmis Nav2 parametre dosyasi.
        keepout_mask: Keepout maskesi .yaml yolu (bos = filtre yok).
        speed_mask: Hiz maskesi .yaml yolu (bos = filtre yok).
        sim_time: use_sim_time ezmesi.

    Returns:
        Dugum eylemleri.
    """
    actions = []
    for prefix, mask in (('keepout', keepout_mask), ('speed', speed_mask)):
        if not mask:
            continue
        actions.append(_node('nav2_map_server', 'map_server', f'{prefix}_filter_mask_server',
                             [resolved, {'yaml_filename': mask}, sim_time]))
        actions.append(_node('nav2_map_server', 'costmap_filter_info_server',
                             f'{prefix}_costmap_filter_info_server', [resolved, sim_time]))
    if speed_mask:
        actions.append(_node('nav2_map_server', 'costmap_filter_info_server',
                             'slow_cost_filter_info_server', [resolved, sim_time]))
    return actions


def _custom_actions(context, enabled: dict, resolved: str, sim_time: dict) -> list:
    """controller_server'i ve kurulu ozel dugumleri olusturur.

    Ozel dugumlerde paket, calistirilabilir ve dugum adi aynidir (docs/ARAYUZ.md).

    Args:
        context: Launch baglami.
        enabled: Bilesen adi -> acilacak mi (stack_layout).
        resolved: Uyarlanmis Nav2 parametre dosyasi.
        sim_time: use_sim_time ezmesi.

    Returns:
        Dugum eylemleri.
    """
    actions = []
    if enabled['local_planner']:
        actions.append(_node(
            'nav2_controller', 'controller_server', 'controller_server',
            [resolved, *_custom_params(context, 'local_planner', sim_time)],
            [('cmd_vel', NAV_CMD_VEL_TOPIC)]))
    for component in ('collision_monitor', 'recovery', 'motion_health'):
        if enabled[component]:
            package = COMPONENT_PACKAGES[component]
            parameters = _custom_params(context, component, sim_time)
            if component in ('collision_monitor', 'recovery'):
                parameters.append(_body_size())
            if component == 'recovery':
                parameters.append(_track_width())
            actions.append(_node(package, package, package, parameters))
    return actions


def generate_launch_description() -> LaunchDescription:
    """Navigasyon launch argumanlarini ve dugum kurucusunu tanimlar.

    Returns:
        Launch tanimi.
    """
    config = os.path.join(get_package_share_directory('navigation'), 'config')
    arguments = [
        DeclareLaunchArgument('map_id', default_value=DEFAULT_MAP_ID,
                              description='Yayinlanmis harita paketinin kimligi (publish_map)'),
        DeclareLaunchArgument('maps_root', default_value=os.path.expanduser(DEFAULT_MAPS_ROOT),
                              description='Harita paketlerinin koku'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(config, 'nav2_params.yaml'),
                              description='Nav2 parametre dosyasi'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Bag oynatirken true'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Lifecycle yoneticileri dugumleri kendisi acsin'),
        DeclareLaunchArgument(
            'navigation_autostart', default_value='true',
            description='lifecycle_manager_navigation kendisi acsin; agv_manager false verir ve '
                        'AMCL pozu gelince manage_nodes STARTUP cagirir'),
    ]
    for component, file_name in CUSTOM_CONFIGS.items():
        arguments.append(DeclareLaunchArgument(
            component, default_value='true',
            description=f'{COMPONENT_PACKAGES[component]} acilsin (kurulu degilse atlanir)'))
        arguments.append(DeclareLaunchArgument(
            f'{component}_params', default_value=os.path.join(config, file_name),
            description=f'{COMPONENT_PACKAGES[component]} parametre dosyasi'))
    return LaunchDescription([*arguments, OpaqueFunction(function=_launch_stack)])
