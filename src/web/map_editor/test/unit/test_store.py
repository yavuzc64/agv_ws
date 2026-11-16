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
"""MapStore birim testleri: ice aktarma, revizyon, dallanma ve etkinlestirme."""

from pathlib import Path
import shutil

from map_editor.core.map_files import load_map, MapMeta, save_map
from map_editor.core.pgm import GrayImage
from map_editor.core.store import MapStore, NotFoundError, StoreError
import pytest
import yaml


@pytest.fixture
def store(tmp_path: Path) -> MapStore:
    """Kokte deneme.yaml bulunan bir depo verir."""
    save_map(tmp_path, MapMeta(resolution_m=0.05, origin=[-1.0, -1.0, 0.0]),
             GrayImage(4, 2, bytes([254] * 8)))
    (tmp_path / 'map.yaml').rename(tmp_path / 'deneme.yaml')
    return MapStore(tmp_path)


def _image(value: int) -> GrayImage:
    """Depo fikstuuruyle ayni boyutta tek degerli goruntu verir."""
    return GrayImage(4, 2, bytes([value] * 8))


def test_import_copies_and_keeps_source(store: MapStore) -> None:
    """Ice aktarma kaynak dosyalara dokunmadan raw revizyonu ve Nav2 YAML'ini yazar."""
    source_before = (store.maps_dir / 'deneme.yaml').read_bytes()
    store.import_map('deneme.yaml', 'kat1')
    assert (store.maps_dir / 'deneme.yaml').read_bytes() == source_before
    assert store.get_active('kat1') == 'raw'
    nav_meta, nav_image = load_map(store.store_dir / 'kat1' / 'map.yaml')
    assert nav_image == _image(254)
    assert nav_meta.origin == [-1.0, -1.0, 0.0]


def test_import_rejects_bad_id_and_duplicate(store: MapStore) -> None:
    """Gecersiz ad ve var olan ad reddedilir."""
    with pytest.raises(StoreError):
        store.import_map('deneme.yaml', '../kacak')
    store.import_map('deneme.yaml', 'kat1')
    with pytest.raises(StoreError):
        store.import_map('deneme.yaml', 'kat1')
    with pytest.raises(NotFoundError):
        store.import_map('yok.yaml', 'kat2')


def test_revisions_never_overwrite(store: MapStore) -> None:
    """Her kayit yeni revizyon acar ve eski revizyonlar aynen kalir."""
    store.import_map('deneme.yaml', 'kat1')
    first = store.save_revision('kat1', 'raw', _image(0), 'duvar', [{'tool': 'brush'}])
    second = store.save_revision('kat1', 'r0001', _image(205), '', [])
    assert (first['revision'], second['revision']) == ('r0001', 'r0002')
    assert not first['branched'] and not second['branched']
    assert store.load_revision('kat1', 'r0001')[1] == _image(0)
    assert store.load_revision('kat1', 'raw')[1] == _image(254)
    assert [r['revision'] for r in store.list_revisions('kat1')] == ['raw', 'r0001', 'r0002']


def test_stale_parent_creates_branch(store: MapStore) -> None:
    """Eski bir revizyondan yapilan kayit kaybolmaz, dal olarak isaretlenir."""
    store.import_map('deneme.yaml', 'kat1')
    store.save_revision('kat1', 'raw', _image(0), '', [])
    branch = store.save_revision('kat1', 'raw', _image(205), '', [])
    assert branch['revision'] == 'r0002' and branch['branched']


def test_size_mismatch_rejected(store: MapStore) -> None:
    """Ust revizyondan farkli boyutlu goruntu kaydedilmez."""
    store.import_map('deneme.yaml', 'kat1')
    with pytest.raises(StoreError):
        store.save_revision('kat1', 'raw', GrayImage(2, 2, bytes(4)), '', [])


def test_activate_points_nav_yaml_and_logs(store: MapStore) -> None:
    """Etkinlestirme Nav2 YAML'ini revizyona yonlendirir ve gecmise ekler."""
    store.import_map('deneme.yaml', 'kat1')
    store.save_revision('kat1', 'raw', _image(0), '', [])
    result = store.set_active('kat1', 'r0001')
    nav_yaml = yaml.safe_load(Path(result['nav_yaml']).read_text())
    assert nav_yaml['image'] == 'revisions/r0001/map.pgm'
    assert load_map(Path(result['nav_yaml']))[1] == _image(0)
    log = yaml.safe_load((store.store_dir / 'kat1' / 'activation_log.yaml').read_text())
    assert [entry['revision'] for entry in log] == ['raw', 'r0001']
    with pytest.raises(NotFoundError):
        store.set_active('kat1', 'r0009')


def test_create_blank_centered(store: MapStore) -> None:
    """Bos harita istenen boyut ve degerle, sifir noktasinda ortalanmis olusur."""
    store.create_blank('cizim', 40, 20, 0.05, 205)
    meta, image = store.load_revision('cizim', 'raw')
    assert (image.width, image.height) == (40, 20)
    assert set(image.pixels) == {205}
    assert meta.origin == pytest.approx([-1.0, -0.5, 0.0])
    with pytest.raises(StoreError):
        store.create_blank('buyuk', 5000, 5000, 0.05, 205)


def test_lists_only_new_layout(store: MapStore) -> None:
    """Liste yalnizca yeni duzendeki haritalari, ice aktarilabilirler kok YAML'leri gosterir."""
    store.import_map('deneme.yaml', 'kat1')
    assert [m['id'] for m in store.list_maps()] == ['kat1']
    assert store.list_importable() == ['deneme.yaml']


def test_root_stays_clean_and_data_in_one_folder(store: MapStore) -> None:
    """Editor kokte yalniz kendi klasorunu acar; harita ve ayarlar onun altindadir."""
    before = {path.name for path in store.maps_dir.iterdir()}
    store.import_map('deneme.yaml', 'kat1')
    store.set_active('kat1', 'raw')
    after = {path.name for path in store.maps_dir.iterdir()}
    assert after == before == {'deneme.yaml', 'map.pgm', 'map_editor'}
    assert (store.data_dir / 'maps' / 'kat1' / 'map.yaml').is_file()
    assert store.config_dir == store.data_dir / 'config' and store.config_dir.is_dir()
    assert not list(store.maps_dir.glob('.tmp-*'))


def test_migrates_legacy_root_layout(tmp_path: Path) -> None:
    """Kokte kalmis eski editor klasoru ve profil yeni yere tasinir, hicbiri silinmez."""
    first = MapStore(tmp_path)
    first.create_blank('kat1', 4, 2, 0.05, 254)
    first.store_dir.joinpath('kat1').rename(tmp_path / 'kat1')
    (tmp_path / 'robot_profile.yaml').write_text('raw: {}\n')
    (tmp_path / 'kat2').mkdir()
    second = MapStore(tmp_path)
    assert sorted(second.migrated) == ['kat1', 'robot_profile.yaml']
    assert not (tmp_path / 'kat1').exists()
    assert [m['id'] for m in second.list_maps()] == ['kat1']
    assert (second.config_dir / 'robot_profile.yaml').read_text() == 'raw: {}\n'
    assert (tmp_path / 'kat2').is_dir()


def test_migration_never_overwrites(tmp_path: Path) -> None:
    """Hedefte ayni adli klasor varsa eski olan yerinde birakilir."""
    first = MapStore(tmp_path)
    first.create_blank('kat1', 4, 2, 0.05, 254)
    shutil.copytree(first.store_dir / 'kat1', tmp_path / 'kat1')
    second = MapStore(tmp_path)
    assert second.migrated == [] and (tmp_path / 'kat1').is_dir()


def _world(meta: MapMeta, height: int, cell_x: int, cell_y: int) -> tuple[float, float]:
    """Hucrenin sol-alt kosesinin map cercevesindeki konumunu verir (satir 0 ustte)."""
    return (meta.origin[0] + cell_x * meta.resolution_m,
            meta.origin[1] + (height - cell_y - 1) * meta.resolution_m)


def test_crop_keeps_world_coordinates(store: MapStore) -> None:
    """Kirpmada her hucrenin dunya koordinati ayni kalir, origin yeniden hesaplanir."""
    store.import_map('deneme.yaml', 'kat1')
    meta, image = store.load_revision('kat1', 'raw')
    pixels = bytearray(image.pixels)
    pixels[1 * 4 + 2] = 0  # hucre (x=2, y=1) dolu
    canvas = {'x0': 1, 'y0': 1, 'width': 3, 'height': 1}
    cropped = GrayImage(3, 1, bytes(pixels[1 * 4 + 1:1 * 4 + 4]))
    record = store.save_revision('kat1', 'raw', cropped, 'kirp', [], None, None, canvas)
    assert record['canvas']['x0'] == 1 and record['canvas']['parent_height'] == 2
    new_meta, new_image = store.load_revision('kat1', record['revision'])
    assert (new_image.width, new_image.height) == (3, 1)
    # Dolu hucre eski (2, 1), yenide (1, 0): dunya konumu ayni olmali.
    assert _world(new_meta, 1, 1, 0) == pytest.approx(_world(meta, 2, 2, 1))
    assert new_image.pixels[1] == 0
    assert (new_meta.resolution_m, new_meta.mode) == (meta.resolution_m, meta.mode)
    raw_before = (store.store_dir / 'kat1' / 'raw' / 'map.yaml').read_bytes()
    assert 'origin' in raw_before.decode()


def test_expand_adds_unknown_margin_with_same_world(store: MapStore) -> None:
    """Genisletmede (negatif x0/y0) eski hucreler dunyada ayni yerde kalir."""
    store.import_map('deneme.yaml', 'kat1')
    meta, image = store.load_revision('kat1', 'raw')
    big = bytearray([205] * (6 * 4))
    for y in range(2):
        for x in range(4):
            big[(y + 1) * 6 + (x + 1)] = image.pixels[y * 4 + x]
    canvas = {'x0': -1, 'y0': -1, 'width': 6, 'height': 4}
    image_big = GrayImage(6, 4, bytes(big))
    record = store.save_revision('kat1', 'raw', image_big, '', [], None, None, canvas)
    new_meta, _ = store.load_revision('kat1', record['revision'])
    assert _world(new_meta, 4, 1, 1) == pytest.approx(_world(meta, 2, 0, 0))
    assert new_meta.origin[0] == pytest.approx(meta.origin[0] - meta.resolution_m)


def test_canvas_must_match_image_and_limits(store: MapStore) -> None:
    """Tuval boyutu goruntuyle uyusmali; hatali tanim reddedilir; canvas'siz boyut degisemez."""
    store.import_map('deneme.yaml', 'kat1')
    small = GrayImage(2, 1, bytes([254, 254]))
    with pytest.raises(StoreError):
        store.save_revision('kat1', 'raw', small, '', [], None, None,
                            {'x0': 0, 'y0': 0, 'width': 3, 'height': 1})
    with pytest.raises(StoreError):
        store.save_revision('kat1', 'raw', small, '', [], None, None,
                            {'x0': 'a', 'y0': 0, 'width': 2, 'height': 1})
    with pytest.raises(StoreError):
        store.save_revision('kat1', 'raw', small, '', [], None, None)
    assert store.list_revisions('kat1')[-1]['revision'] == 'raw'
