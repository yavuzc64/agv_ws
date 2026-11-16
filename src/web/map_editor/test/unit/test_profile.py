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
"""Robot profili cozucusu ve /api/profile yollari icin testler."""

import json
from pathlib import Path

from map_editor.api import EditorApi
from map_editor.core.profile import parse_nav2_params, ProfileError, validate_raw
from map_editor.core.store import MapStore
import pytest

NAV2_PARAMS = (Path(__file__).resolve().parents[5]
               / 'src/navigation/navigation/config/nav2_params.yaml')

SAMPLE = """
global_costmap:
  global_costmap:
    ros__parameters:
      footprint: "[[0.3, 0.2], [0.3, -0.2], [-0.3, -0.2], [-0.3, 0.2]]"
      track_unknown_space: true
      plugins: ["static_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        unknown_cost_value: 255
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 2.5
        inflation_radius: 0.5
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      allow_unknown: false
"""


def test_parse_sample_extracts_all_fields() -> None:
    """Ornek dosyadan footprint, inflation, bilinmeyen alan ayarlari cikar."""
    raw = parse_nav2_params(SAMPLE)
    assert raw['footprint'][0] == [0.3, 0.2]
    assert raw['inflation_radius'] == 0.5 and raw['cost_scaling_factor'] == 2.5
    assert raw['track_unknown_space'] is True and raw['allow_unknown'] is False
    assert raw['unknown_cost_value'] == 255.0
    assert raw['robot_radius'] is None and raw['lethal_cost_threshold'] is None


def test_parse_missing_global_costmap_fails() -> None:
    """global_costmap yoksa anlasilir hata verilir; deger uydurulmaz."""
    with pytest.raises(ProfileError):
        parse_nav2_params('planner_server: {}')
    with pytest.raises(ProfileError):
        parse_nav2_params('[1, 2')


@pytest.mark.skipif(not NAV2_PARAMS.is_file(), reason='nav2_params.yaml yok')
def test_parse_workspace_nav2_params() -> None:
    """Calisma alanindaki gercek param dosyasi cozulur."""
    raw = parse_nav2_params(NAV2_PARAMS.read_text(encoding='utf-8'))
    assert len(raw['footprint']) == 4
    assert raw['inflation_radius'] is not None and raw['allow_unknown'] is not None


def test_validate_rejects_bad_types() -> None:
    """Yanlis tipli alanlar reddedilir, bilinmeyen alanlar atilir."""
    with pytest.raises(ProfileError):
        validate_raw({'track_unknown_space': 'evet'})
    with pytest.raises(ProfileError):
        validate_raw({'footprint': [[0, 0], [1, 1]]})
    assert 'ekstra' not in validate_raw({'ekstra': 1})


def test_profile_api_manual_overrides_file(tmp_path: Path) -> None:
    """Elle kaydedilen profil Nav2 dosyasindan once gelir; yukleme ayni cozucuyu kullanir."""
    params = tmp_path / 'nav2.yaml'
    params.write_text(SAMPLE)
    api = EditorApi(MapStore(tmp_path / 'maps'), str(params))
    first = api.handle('GET', '/api/profile', b'').body
    assert first['source'] == 'nav2_params' and first['raw']['inflation_radius'] == 0.5
    uploaded = api.handle('POST', '/api/profile/parse', json.dumps({'yaml_text': SAMPLE}).encode())
    assert uploaded.status == 200 and uploaded.body['raw']['footprint'][0] == [0.3, 0.2]
    manual = {'raw': {'robot_radius': 0.4, 'track_unknown_space': False, 'allow_unknown': True}}
    assert api.handle('POST', '/api/profile', json.dumps(manual).encode()).status == 200
    second = api.handle('GET', '/api/profile', b'').body
    assert second['source'] == 'manual' and second['raw']['robot_radius'] == 0.4
    assert second['raw']['footprint'] is None
    bad = api.handle('POST', '/api/profile', json.dumps({'raw': {'robot_radius': 'x'}}).encode())
    assert bad.status == 400


def test_profile_api_without_file_is_empty(tmp_path: Path) -> None:
    """Dosya ve kayit yoksa bos profil doner."""
    api = EditorApi(MapStore(tmp_path / 'maps'))
    body = api.handle('GET', '/api/profile', b'').body
    assert body['source'] == 'none' and all(v is None for v in body['raw'].values())


def test_profile_saved_under_config_dir(tmp_path: Path) -> None:
    """Elle kaydedilen profil maps_dir kokune degil map_editor/config altina yazilir."""
    store = MapStore(tmp_path / 'maps')
    api = EditorApi(store)
    body = {'raw': {'robot_radius': 0.4, 'track_unknown_space': False, 'allow_unknown': True}}
    assert api.handle('POST', '/api/profile', json.dumps(body).encode()).status == 200
    assert (store.config_dir / 'robot_profile.yaml').is_file()
    assert not (store.maps_dir / 'robot_profile.yaml').exists()
