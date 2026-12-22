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
"""MapEditorNode testi: parametrelerle acilir, HTTP'den sayfa ve API sunar.

Gercek robotun suruculeriyle karsilasmamak icin ROS_DOMAIN_ID 95 ve yalnizca localhost
kullanilir.
"""

import json
from pathlib import Path
import urllib.request

from map_editor.node import MapEditorNode
import pytest
import rclpy
from rclpy.parameter import Parameter

WEB_ROOT = Path(__file__).resolve().parents[2] / 'web'


@pytest.fixture
def node(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    """Bos portta, gecici harita klasoruyle calisan dugum verir."""
    # Domain rclpy.init sirasinda okunur; 95 gercek robot oturumuyla (42) karsilasmaz.
    monkeypatch.setenv('ROS_DOMAIN_ID', '95')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init()
    editor = MapEditorNode(parameter_overrides=[
        Parameter('maps_dir', value=str(tmp_path)),
        Parameter('bind_address', value='127.0.0.1'),
        Parameter('port', value=0),
        Parameter('web_root', value=str(WEB_ROOT)),
    ])
    yield editor
    editor.stop_server()
    editor.destroy_node()
    rclpy.try_shutdown()


def test_node_serves_page_and_api(node: MapEditorNode) -> None:
    """Dugum bos portta acilir, ana sayfayi ve API'yi sunar."""
    base = 'http://127.0.0.1:%d' % node.port
    with urllib.request.urlopen(base + '/') as response:
        assert 'Harita Edit' in response.read().decode('utf-8')
    with urllib.request.urlopen(base + '/js/main.mjs') as response:
        assert response.headers['Content-Type'].startswith('text/javascript')
    with urllib.request.urlopen(base + '/api/maps') as response:
        assert json.loads(response.read())['maps'] == []
