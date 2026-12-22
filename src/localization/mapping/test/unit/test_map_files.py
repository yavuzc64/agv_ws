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

"""map_files saf islevlerinin birim testleri (ROS gerekmez)."""

from datetime import datetime
import os

from mapping.map_files import (find_latest_posegraph, grid_digest, grid_to_pgm,
                               map_base_name, map_yaml_text, pgm_to_grid, session_directory,
                               write_map, yaw_from_quaternion)


def test_pgm_flips_rows_and_maps_values() -> None:
    """Alt satir PGM'de sona yazilir; dolu, bos ve bilinmeyen dogru gri olur."""
    pgm = grid_to_pgm(3, 2, [0, 100, -1, 50, 20, 70])
    header = b'P5\n3 2\n255\n'
    assert pgm.startswith(header)
    assert list(pgm[len(header):]) == [205, 254, 0, 254, 0, 205]


def test_digest_changes_with_content() -> None:
    """Hucre degisince ozet degisir, ayni icerikte sabit kalir."""
    assert grid_digest(2, 1, [0, 100]) == grid_digest(2, 1, [0, 100])
    assert grid_digest(2, 1, [0, 100]) != grid_digest(2, 1, [0, -1])


def test_session_directory_and_name_use_date_and_time() -> None:
    """Klasor YYYY-MM-DD, dosya adi map_HHMMSS olur."""
    now = datetime(2026, 11, 20, 14, 5, 9)
    assert session_directory('/maps', now) == '/maps/2026-11-20'
    assert map_base_name(now) == 'map_140509'


def test_write_map_creates_folder_and_files(tmp_path) -> None:
    """Klasor yoksa olusur; yaml pgm'e ayni klasorden isaret eder."""
    directory = str(tmp_path / '2026-11-20')
    yaml_path = write_map(directory, 'map_1', 2, 1, [0, 100], 0.05, (-1.0, 2.0))
    assert (tmp_path / '2026-11-20' / 'map_1.pgm').exists()
    text = open(yaml_path).read()
    assert text == map_yaml_text('map_1.pgm', 0.05, (-1.0, 2.0))
    assert 'image: map_1.pgm' in text and 'origin: [-1.0, 2.0, 0.0]' in text


def test_find_latest_posegraph_needs_data_pair(tmp_path) -> None:
    """Yalniz .data cifti olan en yeni pose graph secilir, uzantisiz doner."""
    day = tmp_path / '2026-11-20'
    day.mkdir()
    for name, mtime in (('map_1', 100), ('map_2', 200), ('map_3', 300)):
        (day / (name + '.posegraph')).write_text('x')
        if name != 'map_3':
            (day / (name + '.data')).write_text('x')
        os.utime(day / (name + '.posegraph'), (mtime, mtime))
    assert find_latest_posegraph(str(tmp_path)) == str(day / 'map_2')
    assert find_latest_posegraph(str(tmp_path / 'yok')) is None
    assert abs(yaw_from_quaternion(0.0, 1.0)) < 1e-9


def test_pgm_round_trip() -> None:
    """Yazilip geri okunan izgara dolu, bos ve bilinmeyeni korur."""
    data = [0, 100, -1, 100, 0, -1]
    assert pgm_to_grid(grid_to_pgm(3, 2, data)) == (3, 2, data)
