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

"""Cakisan surec tespiti."""

import pathlib

from agv_manager.nodes.leftover import find_conflicts, is_conflicting

NODES = ['roboteq_driver', 'twist_mux']
LAUNCHES = [('navigation', 'navigation.launch.py')]


def test_matches_group_nodes_and_launches_only() -> None:
    """Grubun dugumu ya da launch'i cakisir; baska surec cakismaz."""
    assert is_conflicting(['x', '--ros-args', '-r', '__node:=twist_mux'], NODES, LAUNCHES)
    assert is_conflicting(
        ['python3', '/opt/ros/jazzy/bin/ros2', 'launch', 'navigation', 'navigation.launch.py'],
        NODES, LAUNCHES)
    assert not is_conflicting(
        ['python3', '/opt/ros/jazzy/bin/ros2', 'launch', 'navigation', 'record_route.launch.py'],
        NODES, LAUNCHES)
    assert not is_conflicting(['x', '-r', '__node:=agv_console'], NODES, LAUNCHES)


def test_only_processes_of_the_same_domain_are_reported(tmp_path: pathlib.Path) -> None:
    """Baska domaindeki ayni dugum cakisma sayilmaz."""
    for pid, domain in (('11', '42'), ('12', '94')):
        folder = tmp_path / pid
        folder.mkdir()
        (folder / 'cmdline').write_bytes(b'node\0-r\0__node:=roboteq_driver\0')
        (folder / 'environ').write_bytes(f'A=1\0ROS_DOMAIN_ID={domain}\0'.encode())
    assert [pid for pid, _ in find_conflicts(NODES, LAUNCHES, '42', str(tmp_path))] == [11]
