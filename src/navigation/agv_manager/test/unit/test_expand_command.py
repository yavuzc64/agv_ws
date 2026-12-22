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

"""Grup komutlarindaki $(map_id) ve $(maps_root) acilimini denetler (ROS dugumu acilmaz)."""

import os

from agv_manager.nodes.manager_node import expand_command


def test_map_substitutions_are_expanded() -> None:
    """$(map_id) ve $(maps_root) degerleriyle, ~ ise ev dizinine acilir."""
    command = ['ros2', 'launch', 'navigation', 'navigation.launch.py', 'map_id:=$(map_id)',
               'maps_root:=$(maps_root)']
    result = expand_command(command, {'map_id': 'kat0', 'maps_root': '~/agv_ws/maps/nav'})
    assert result[4] == 'map_id:=kat0'
    assert result[5] == 'maps_root:=' + os.path.expanduser('~/agv_ws/maps/nav')


def test_command_without_substitutions_is_unchanged() -> None:
    """Degisken icermeyen komut aynen kalir."""
    assert expand_command(['ros2', 'run', 'x']) == ['ros2', 'run', 'x']
