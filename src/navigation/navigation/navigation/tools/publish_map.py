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

"""Harita editorunun bir revizyonunu navigasyon paketi olarak yayinlar.

    ros2 run navigation publish_map deneme_4_temiz --as deneme_4_temiz --floor 0
    ros2 run navigation publish_map deneme_4_temiz --as deneme_4_temiz --floor 0 --revision r0003

Editor haritasi maps/map_editor/maps/<editor_id>/ altindadir; paket maps/nav/<map_id>/
altina yazilir (git'e girer). Revizyon verilmezse editorun etkin revizyonu yayinlanir.
Is akisi: docs/HARITA_YAYINLAMA.md.
"""

import argparse
import os
from pathlib import Path
import sys
from typing import Optional, Sequence

from navigation.core.map_bundle import BundleError, publish_bundle

DEFAULT_EDITOR_ROOT = '~/agv_ws/maps/map_editor/maps'
DEFAULT_OUT_ROOT = '~/agv_ws/maps/nav'


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Komut satirindan yayinlama yapar.

    Args:
        argv: Argumanlar; None ise sys.argv.

    Returns:
        Cikis kodu (0 basari, 1 editor verisi hatasi).
    """
    parser = argparse.ArgumentParser(description='Editor revizyonunu navigasyon paketi yapar.')
    parser.add_argument('editor_id', help='Editordeki harita kimligi')
    parser.add_argument('--as', dest='map_id', required=True, help='Paketin harita kimligi')
    parser.add_argument('--floor', required=True, help='Kat (ornek: 0)')
    parser.add_argument('--revision', default=None, help='raw ya da rNNNN (varsayilan: etkin)')
    parser.add_argument('--editor-root', default=DEFAULT_EDITOR_ROOT,
                        help='Editor harita depolarinin koku')
    parser.add_argument('--out-root', default=DEFAULT_OUT_ROOT, help='Paketlerin yazilacagi kok')
    arguments = parser.parse_args(argv)
    editor_dir = Path(os.path.expanduser(arguments.editor_root)) / arguments.editor_id
    try:
        result = publish_bundle(
            editor_dir, arguments.map_id, arguments.floor,
            Path(os.path.expanduser(arguments.out_root)), arguments.revision)
    except BundleError as error:
        print(f'HATA: {error}', file=sys.stderr)
        return 1
    for warning in result.warnings:
        print(f'UYARI: {warning}')
    print(f'yayinlandi: {result.directory} (ozet {result.bundle_sha[:12]})')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
