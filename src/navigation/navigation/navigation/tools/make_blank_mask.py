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

"""Bir haritayla ayni boyutta bos (kisitsiz) keepout ve hiz maskesi uretir.

Maske editoru hazir olana kadar filtre zincirini calistirmak icindir: bos maskede keepout
bolgesi ve hiz siniri yoktur. Maske haritayla ayni orijin, boyut ve cozunurluktedir.

    ros2 run navigation make_blank_mask ~/agv_ws/maps/deneme_4.yaml
    ros2 run navigation make_blank_mask ~/agv_ws/maps/deneme_4.yaml --out-dir ~/agv_ws/maps/masks
"""

import argparse
import os
from typing import List, Optional, Sequence, Tuple

import yaml

FREE_PIXEL = 255
"""Maske pikseli: mode scale'de 255 doluluk 0 demektir (keepout yok, hiz siniri yok)."""

MASK_KINDS = ('keepout', 'speed')


def read_pgm_size(data: bytes) -> Tuple[int, int]:
    """Ikili PGM (P5) basligindan genislik ve yuksekligi okur.

    Args:
        data: PGM dosyasinin icerigi.

    Returns:
        (genislik, yukseklik) piksel.

    Raises:
        ValueError: Dosya P5 PGM degilse.
    """
    tokens: List[bytes] = []
    position = 0
    while len(tokens) < 3:
        line_end = data.index(b'\n', position)
        line = data[position:line_end].split(b'#')[0]
        tokens += line.split()
        position = line_end + 1
    if tokens[0] != b'P5':
        raise ValueError('yalniz ikili PGM (P5) desteklenir')
    return int(tokens[1]), int(tokens[2])


def write_blank_masks(map_yaml: str, out_dir: str) -> List[str]:
    """Haritanin bos keepout ve hiz maskelerini yazar.

    Args:
        map_yaml: Harita .yaml yolu.
        out_dir: Maskelerin yazilacagi klasor.

    Returns:
        Yazilan maske .yaml dosyalarinin yollari.
    """
    with open(map_yaml) as handle:
        map_info = yaml.safe_load(handle)
    image_path = map_info['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), image_path)
    with open(image_path, 'rb') as handle:
        width, height = read_pgm_size(handle.read())
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(map_yaml))[0]
    written = []
    for kind in MASK_KINDS:
        image_name = f'{stem}_{kind}.pgm'
        with open(os.path.join(out_dir, image_name), 'wb') as handle:
            handle.write(f'P5\n{width} {height}\n255\n'.encode())
            handle.write(bytes([FREE_PIXEL]) * (width * height))
        mask_info = {
            'image': image_name, 'mode': 'scale', 'resolution': map_info['resolution'],
            'origin': map_info['origin'], 'negate': 0, 'occupied_thresh': 1.0,
            'free_thresh': 0.0}
        yaml_path = os.path.join(out_dir, f'{stem}_{kind}.yaml')
        with open(yaml_path, 'w') as handle:
            yaml.safe_dump(mask_info, handle, sort_keys=False)
        written.append(yaml_path)
    return written


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Komut satirindan bos maskeleri uretir.

    Args:
        argv: Argumanlar; None ise sys.argv.

    Returns:
        Cikis kodu.
    """
    parser = argparse.ArgumentParser(description='Bos keepout ve hiz maskesi uretir.')
    parser.add_argument('map_yaml', help='Harita .yaml yolu')
    parser.add_argument('--out-dir', default=None,
                        help='Cikti klasoru (varsayilan: <harita>/masks)')
    arguments = parser.parse_args(argv)
    map_yaml = os.path.expanduser(arguments.map_yaml)
    out_dir = os.path.expanduser(arguments.out_dir) if arguments.out_dir else os.path.join(
        os.path.dirname(os.path.abspath(map_yaml)), 'masks')
    for path in write_blank_masks(map_yaml, out_dir):
        print(path)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
