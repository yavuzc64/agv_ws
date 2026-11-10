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

"""Nav2 ayar dosyalarinin tutarliligini denetler (ROS gerekmez)."""

from pathlib import Path
import xml.etree.ElementTree as ElementTree

import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
LIFECYCLE_MANAGERS = ('lifecycle_manager_localization', 'lifecycle_manager_navigation')


def _load_params() -> dict:
    """nav2_params.yaml dosyasini okur."""
    return yaml.safe_load((PACKAGE_ROOT / 'config' / 'nav2_params.yaml').read_text())


def _parameters(params: dict, node_name: str) -> dict:
    """Bir dugumun ros__parameters sozlugunu dondurur."""
    return params[node_name]['ros__parameters']


def test_every_managed_node_has_a_parameter_section() -> None:
    """Lifecycle yoneticilerinin yonettigi her dugumun parametre bolumu vardir."""
    params = _load_params()
    for manager in LIFECYCLE_MANAGERS:
        for node_name in _parameters(params, manager)['node_names']:
            assert node_name in params, f'{node_name} icin bolum yok'


def test_each_node_is_managed_by_exactly_one_group() -> None:
    """Hicbir dugum iki grupta birden ya da hic yer almaz; gruplar birbirini dusurmez."""
    params = _load_params()
    names = [n for m in LIFECYCLE_MANAGERS for n in _parameters(params, m)['node_names']]
    assert len(names) == len(set(names))
    assert set(names) == {'map_server', 'amcl', 'planner_server', 'controller_server',
                          'behavior_server', 'bt_navigator'}


def test_robot_never_drives_backwards() -> None:
    """G9: controller geri gitmez, behavior_server'da backup yoktur."""
    params = _load_params()
    controller = _parameters(params, 'controller_server')['FollowPath']
    assert controller['allow_reversing'] is False
    assert 'backup' not in _parameters(params, 'behavior_server')['behavior_plugins']


def test_velocity_commands_are_plain_twist() -> None:
    """Surucu Twist bekler; Nav2 TwistStamped yayinlamaz."""
    params = _load_params()
    assert _parameters(params, 'controller_server')['enable_stamped_cmd_vel'] is False
    assert _parameters(params, 'behavior_server')['enable_stamped_cmd_vel'] is False


def test_behavior_tree_is_valid_and_has_no_backup() -> None:
    """Davranis agaci okunabilir ve BackUp dugumu icermez."""
    tree = ElementTree.parse(PACKAGE_ROOT / 'behavior_trees' / 'navigate_to_pose_forward_only.xml')
    tags = {element.tag for element in tree.iter()}
    assert 'BehaviorTree' in tags
    assert 'BackUp' not in tags
