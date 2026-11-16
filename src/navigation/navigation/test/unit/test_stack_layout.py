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

"""stack_layout karar mantigini denetler (ROS gerekmez)."""

from pathlib import Path

from navigation.core.stack_layout import (
    apply_layout, COMPONENT_PACKAGES, filter_nodes, KEEPOUT_NODES, select_components, SPEED_NODES)
import yaml

PARAMS = yaml.safe_load(
    (Path(__file__).resolve().parents[2] / 'config' / 'nav2_params.yaml').read_text())
ALL_REQUESTED = {component: True for component in COMPONENT_PACKAGES}
ALL_INSTALLED = set(COMPONENT_PACKAGES.values())


def test_nothing_installed_keeps_only_planner() -> None:
    """Ozel paket yokken yalniz planlayici acilir, her eksik icin uyari vardir."""
    layout = select_components(ALL_REQUESTED, set())
    assert layout.lifecycle['lifecycle_manager_navigation'] == ['planner_server']
    assert not any(layout.enabled.values())
    assert len(layout.warnings) == len(COMPONENT_PACKAGES) + 1


def test_everything_installed_manages_custom_lifecycle_nodes() -> None:
    """Tum paketler kuruluyken monitor ve kurtarma navigasyon grubuna girer."""
    layout = select_components(ALL_REQUESTED, ALL_INSTALLED)
    assert layout.lifecycle['lifecycle_manager_navigation'] == [
        'planner_server', 'controller_server', 'agv_collision_monitor', 'agv_recovery']
    assert all(layout.enabled.values())
    assert layout.warnings == []


def test_plain_nodes_are_not_lifecycle_managed() -> None:
    """motion_health ve mission duz dugumdur; lifecycle listelerinde yer almaz."""
    layout = select_components(ALL_REQUESTED, ALL_INSTALLED)
    managed = {n for nodes in layout.lifecycle.values() for n in nodes}
    assert 'agv_motion_health' not in managed and 'agv_mission' not in managed


def test_disabled_component_is_skipped_without_warning() -> None:
    """Kullanicinin kapattigi kurulu bilesen sessizce atlanir."""
    requested = dict(ALL_REQUESTED, recovery=False)
    layout = select_components(requested, ALL_INSTALLED)
    assert not layout.enabled['recovery']
    assert 'agv_recovery' not in layout.lifecycle['lifecycle_manager_navigation']
    assert layout.warnings == []


def test_controller_needs_the_local_planner_plugin() -> None:
    """Eklenti yoksa controller_server acilmaz (configure'da duserdi)."""
    installed = ALL_INSTALLED - {'agv_local_planner'}
    layout = select_components(ALL_REQUESTED, installed)
    assert 'controller_server' not in layout.lifecycle['lifecycle_manager_navigation']
    assert 'agv_collision_monitor' in layout.lifecycle['lifecycle_manager_navigation']


def test_filter_nodes_follow_given_masks() -> None:
    """Yalniz maskesi verilen filtrenin sunuculari acilir."""
    assert filter_nodes(False, False) == []
    assert filter_nodes(True, False) == KEEPOUT_NODES
    assert filter_nodes(True, True) == KEEPOUT_NODES + SPEED_NODES


def test_apply_layout_without_masks_drops_filters_and_empty_lists() -> None:
    """Maske yoksa filtre listeleri ve bos node_names yazilmaz; rcl bos listeyi reddeder."""
    layout = select_components(ALL_REQUESTED, set())
    result = apply_layout(PARAMS, layout, False, False)
    assert 'filters' not in result['global_costmap']['global_costmap']['ros__parameters']
    assert 'filters' not in result['local_costmap']['local_costmap']['ros__parameters']
    assert 'node_names' not in result['lifecycle_manager_filters']['ros__parameters']
    assert (result['lifecycle_manager_navigation']['ros__parameters']['node_names']
            == ['planner_server'])


def test_apply_layout_with_keepout_only() -> None:
    """Yalniz keepout maskesiyle hiz filtresi cikar, keepout iki costmap'te kalir."""
    layout = select_components(ALL_REQUESTED, ALL_INSTALLED)
    result = apply_layout(PARAMS, layout, True, False)
    assert result['global_costmap']['global_costmap']['ros__parameters']['filters'] == [
        'keepout_filter']
    assert result['local_costmap']['local_costmap']['ros__parameters']['filters'] == [
        'keepout_filter']
    assert result['lifecycle_manager_filters']['ros__parameters']['node_names'] == KEEPOUT_NODES


def test_apply_layout_does_not_modify_input() -> None:
    """Girdi parametre agaci degismez."""
    before = yaml.safe_dump(PARAMS)
    apply_layout(PARAMS, select_components(ALL_REQUESTED, set()), False, False)
    assert yaml.safe_dump(PARAMS) == before
