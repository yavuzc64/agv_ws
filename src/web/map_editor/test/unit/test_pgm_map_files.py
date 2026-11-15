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
"""PGM okuma/yazma ve harita YAML'i birim testleri."""

from pathlib import Path

from map_editor.core.map_files import load_map, MapFileError, MapMeta, save_map
from map_editor.core.pgm import encode_pgm, GrayImage, parse_pgm, PgmError
import pytest


def test_p5_round_trip() -> None:
    """Yazilan P5 goruntu ayni piksellerle geri okunur."""
    image = GrayImage(3, 2, bytes([0, 205, 254, 254, 0, 205]))
    assert parse_pgm(encode_pgm(image)) == image


def test_p5_header_with_comment() -> None:
    """Baslikta yorum satiri olan P5 okunur."""
    data = b'P5\n# CREATOR: map_saver\n2 1\n255\n' + bytes([0, 254])
    assert parse_pgm(data).pixels == bytes([0, 254])


def test_p2_ascii_and_maxval_scaling() -> None:
    """P2 metin bicimi okunur ve 255 disi maxval olceklenir."""
    image = parse_pgm(b'P2\n2 1\n15\n0 15\n')
    assert image.pixels == bytes([0, 255])


def test_rejects_16_bit_and_short_data() -> None:
    """16 bit ve eksik veri reddedilir."""
    with pytest.raises(PgmError):
        parse_pgm(b'P5\n1 1\n65535\n\x00\x00')
    with pytest.raises(PgmError):
        parse_pgm(b'P5\n2 2\n255\n\x00')


def test_save_and_load_map(tmp_path: Path) -> None:
    """save_map ciktisi load_map ile ayni metadata ve piksellerle okunur."""
    meta = MapMeta(resolution_m=0.05, origin=[-1.0, -2.0, 0.0])
    image = GrayImage(2, 2, bytes([0, 205, 254, 0]))
    yaml_path = save_map(tmp_path, meta, image)
    loaded_meta, loaded_image = load_map(yaml_path)
    assert loaded_meta == meta
    assert loaded_image == image


def test_negate_map_is_normalized(tmp_path: Path) -> None:
    """Haritada negate 1 ise pikseller ters cevrilerek okunur."""
    (tmp_path / 'm.pgm').write_bytes(encode_pgm(GrayImage(2, 1, bytes([255, 0]))))
    (tmp_path / 'm.yaml').write_text(
        'image: m.pgm\nresolution: 0.1\norigin: [0, 0, 0]\nnegate: 1\n')
    _, image = load_map(tmp_path / 'm.yaml')
    assert image.pixels == bytes([0, 255])


def test_missing_resolution_is_error(tmp_path: Path) -> None:
    """Eksik resolution alani hata verir."""
    (tmp_path / 'm.yaml').write_text('image: m.pgm\n')
    with pytest.raises(MapFileError):
        load_map(tmp_path / 'm.yaml')
