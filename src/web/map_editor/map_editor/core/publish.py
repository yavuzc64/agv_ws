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

"""Editordeki haritayi navigasyon paketi olarak yayinlar (bicim: navigation.core.map_bundle).

Paket koku maps_dir/nav'dir. Katin paketi varsa ayni kimlikle, yoksa editor harita kimligiyle
yayinlanir.
"""

from pathlib import Path

from map_editor.core.store import MapStore, StoreError
from navigation.core.map_bundle import BundleError, load_building, publish_bundle
import yaml


def _source_map(nav_root: Path, map_id: str) -> str:
    """Paketin hangi editor haritasindan yayinlandigini manifest'ten okur.

    Args:
        nav_root: Paket koku.
        map_id: Paket kimligi.

    Returns:
        Editor harita kimligi; okunamazsa bos.
    """
    path = nav_root / map_id / 'manifest.yaml'
    if not path.is_file():
        return ''
    manifest = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    return str((manifest.get('source') or {}).get('editor_map', ''))


def published_floors(store: MapStore) -> dict:
    """Katlarin yayinlanmis paketlerini verir.

    Args:
        store: Harita deposu.

    Returns:
        Kat -> {map_id, editor_map}.
    """
    nav_root = store.maps_dir / 'nav'
    try:
        floors = load_building(nav_root)
    except BundleError:
        # Editor acilabilsin; bozuk ayar dosyasi yayinda hata olarak gosterilir.
        return {}
    return {floor: {'map_id': map_id, 'editor_map': _source_map(nav_root, map_id)}
            for floor, map_id in floors.items()}


def list_maps_with_floor(store: MapStore) -> list[dict]:
    """Haritalari katlariyla listeler; kat girilmemisse yayinlanmis paketinden alinir.

    Args:
        store: Harita deposu.

    Returns:
        Harita ozetleri (floor alani bos olabilir).
    """
    published = {entry['editor_map']: floor for floor, entry in published_floors(store).items()}
    maps = store.list_maps()
    for entry in maps:
        entry['floor'] = entry['floor'] or published.get(entry['id'], '')
    return maps


def publish_map(store: MapStore, editor_id: str) -> dict:
    """Haritanin etkin revizyonunu katinin paketi olarak yayinlar.

    Args:
        store: Harita deposu.
        editor_id: Editor harita kimligi.

    Returns:
        map_id, floor, warnings ve yeni published tablosu.

    Raises:
        StoreError: Kat girilmemisse ya da editor verisi yayinlanamiyorsa.
    """
    directory = store.map_directory(editor_id)
    floor = next((entry['floor'] for entry in list_maps_with_floor(store)
                  if entry['id'] == editor_id), '')
    if not floor:
        raise StoreError('once haritanin katini girin')
    current = published_floors(store).get(floor)
    map_id = current['map_id'] if current and current['editor_map'] == editor_id else editor_id
    try:
        result = publish_bundle(directory, map_id, floor, store.maps_dir / 'nav')
    except BundleError as error:
        raise StoreError(f'yayinlanamadi: {error}') from error
    return {'map_id': map_id, 'floor': floor, 'warnings': result.warnings,
            'published': published_floors(store)}
