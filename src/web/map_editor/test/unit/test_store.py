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
    nav_meta, nav_image = load_map(store.maps_dir / 'kat1' / 'map.yaml')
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
    log = yaml.safe_load((store.maps_dir / 'kat1' / 'activation_log.yaml').read_text())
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
