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

"""Harita klasorlerini ve revizyonlarini yoneten, hicbir dosyanin ustune yazmayan depo.

Editorun urettigi ve kullandigi her sey maps_dir altindaki tek bir klasorde durur
(data_dir = maps_dir/map_editor); maps_dir kokune yeni dosya yazilmaz:

    map_editor/maps/<map_id>/raw/               kaynak harita, bir kez yazilir, degismez
    map_editor/maps/<map_id>/revisions/rNNNN/   her kayit yeni bir klasor; eskisi silinmez
        map.pgm/.yaml, revision.yaml, operations.json
        zones.yaml                bolge katmanlari (map cercevesinde metre)
        waypoints.yaml            isimli hedef / ara noktalar (PoseStamped pose duzeni)
        masks/<katman>.pgm/.yaml  her bolge katmaninin Nav2 maskesi
    map_editor/maps/<map_id>/active.yaml        etkin revizyon (editorun kaydi)
    map_editor/maps/<map_id>/map.yaml           Nav2'nin okudugu, etkin revizyona isaret eden YAML
    map_editor/maps/<map_id>/masks/<katman>.yaml  etkin revizyonun maskelerine isaret eden YAML'lar
    map_editor/maps/<map_id>/masks/index.yaml   etkin maske katmanlari ve ozellikleri
    map_editor/maps/<map_id>/activation_log.yaml  etkinlestirme gecmisi
    map_editor/config/                          haritalar arasi ayarlar (robot_profile.yaml, ...)

maps_dir kokundeki eski tek dosyali haritalar (deneme.yaml gibi) yalnizca kopyalanarak
ice aktarilir, kendilerine dokunulmaz. Eski duzende kokte duran editor klasorleri ilk
acilista yeni yerine tasinir (rename; hicbir sey silinmez veya uzerine yazilmaz).
"""

from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import tempfile
import threading

from map_editor.core.map_files import (
    load_map, MAP_IMAGE_NAME, MAP_YAML_NAME, MapMeta, save_map, trinary_labels,
    write_yaml_atomic)
from map_editor.core.pgm import GrayImage
from map_editor.core.waypoints import empty_waypoints, validate_waypoints
from map_editor.core.zones import empty_zones, mask_meta, rasterize_layer, validate_zones
import yaml

RAW_REVISION = 'raw'
MAP_ID_PATTERN = re.compile(r'^[a-z0-9][a-z0-9_-]{0,63}$')
REVISION_PATTERN = re.compile(r'^r(\d{4,})$')
REVISION_META_NAME = 'revision.yaml'
OPERATIONS_NAME = 'operations.json'
SOURCE_META_NAME = 'source.yaml'
ACTIVE_NAME = 'active.yaml'
ACTIVATION_LOG_NAME = 'activation_log.yaml'
ZONES_NAME = 'zones.yaml'
WAYPOINTS_NAME = 'waypoints.yaml'
FLOOR_NAME = 'floor.yaml'
FLOOR_PATTERN = re.compile(r'^-?[0-9]{1,3}$')
EDITS_NAME = 'edits.json'
MAX_EDITS_BYTES = 2 * 1024 * 1024
MASKS_DIR_NAME = 'masks'
MASK_INDEX_NAME = 'index.yaml'
MAX_NOTE_LENGTH = 500
# maps_dir altinda editorun tek klasoru ve alt klasorleri; yeni dosya turu icin burada
# bir alt klasor tanimlanir, kokte dosya acilmaz.
DATA_DIR_NAME = 'map_editor'
STORE_SUBDIR = 'maps'
CONFIG_SUBDIR = 'config'
# Eski duzende profil maps_dir kokundeydi; yalnizca tasima icin bilinir.
LEGACY_PROFILE_NAME = 'robot_profile.yaml'
# Elle cizim icin ust sinir; 4000 x 4000 hucre 0.05 m'de 200 m x 200 m eder ve
# tarayicida yaklasik 16 MB tutar.
MAX_MAP_CELLS = 4000 * 4000


class StoreError(ValueError):
    """Istek gecersiz oldugunda atilir; mesaj kullaniciya gosterilebilir."""


class NotFoundError(StoreError):
    """Istenen harita veya revizyon yoksa atilir."""


class ConflictError(StoreError):
    """Kayit onay gerektiren bir uyari tasiyorsa (kirmizi rapor onaysiz) atilir."""


def _now_iso() -> str:
    """UTC zamani saniye hassasiyetinde ISO 8601 metni olarak verir.

    Returns:
        Ornek: 2026-11-15T10:20:30+00:00.
    """
    return datetime.now(timezone.utc).replace(microsecond=0).isoformat()


def validate_map_id(map_id: str) -> str:
    """Harita kimliginin guvenli bir klasor adi oldugunu denetler.

    Args:
        map_id: Kullanicidan gelen kimlik.

    Returns:
        Ayni kimlik.

    Raises:
        StoreError: Kimlik kucuk harf, rakam, alt cizgi ve tire disinda karakter iceriyorsa.
    """
    if not isinstance(map_id, str) or not MAP_ID_PATTERN.match(map_id):
        raise StoreError('harita adi yalnizca kucuk harf, rakam, _ ve - icerebilir')
    return map_id


def is_revision_id(revision: str) -> bool:
    """Metnin gecerli bir revizyon kimligi (raw veya rNNNN) olup olmadigini soyler.

    Args:
        revision: Denetlenecek metin.

    Returns:
        Gecerliyse True.
    """
    return revision == RAW_REVISION or bool(REVISION_PATTERN.match(revision or ''))


class MapStore:
    """maps_dir/map_editor altindaki haritalari ve revizyonlarini yonetir.

    Yazma islemleri tek bir kilitle sirayla yapilir; okuma islemleri kilitsizdir cunku
    yazilan her dosya ve klasor yerine atomik olarak tasinir.
    """

    def __init__(self, maps_dir: Path) -> None:
        """Depoyu verilen kok klasorle kurar.

        Args:
            maps_dir: Harita kok klasoru; yoksa olusturulur. Eski haritalarin ice aktarma
                kaynagidir; editorun kendi dosyalari data_dir altinda durur.
        """
        self.maps_dir = Path(maps_dir).expanduser().resolve()
        self.data_dir = self.maps_dir / DATA_DIR_NAME
        self.store_dir = self.data_dir / STORE_SUBDIR
        self.config_dir = self.data_dir / CONFIG_SUBDIR
        self.store_dir.mkdir(parents=True, exist_ok=True)
        self.config_dir.mkdir(parents=True, exist_ok=True)
        self._write_lock = threading.Lock()
        # Haritalar arasi ayar dosyalari (alignments.yaml) ayni kilidi kullanir.
        self.write_lock = self._write_lock
        self.migrated = self._migrate_legacy_layout()

    def _migrate_legacy_layout(self) -> list[str]:
        """Kokte duran eski duzendeki editor klasorlerini ve profili yeni yerine tasir.

        Tasima os.rename ile yapilir (ayni dosya sistemi, atomik); hedef doluysa o oge
        yerinde birakilir, hicbir sey silinmez veya uzerine yazilmaz.

        Returns:
            Tasinan ogelerin kok klasore gore adlari.
        """
        moved = []
        for entry in sorted(self.maps_dir.iterdir()):
            if entry.is_dir() and MAP_ID_PATTERN.match(entry.name) \
                    and (entry / RAW_REVISION / MAP_YAML_NAME).is_file():
                target = self.store_dir / entry.name
            elif entry.is_file() and entry.name == LEGACY_PROFILE_NAME:
                target = self.config_dir / entry.name
            else:
                continue
            if not target.exists():
                os.rename(entry, target)
                moved.append(entry.name)
        return moved

    def _map_dir(self, map_id: str) -> Path:
        """Var olan bir haritanin klasorunu verir.

        Args:
            map_id: Harita kimligi.

        Returns:
            Klasor yolu.
        """
        directory = self.store_dir / validate_map_id(map_id)
        if not (directory / RAW_REVISION / MAP_YAML_NAME).is_file():
            raise NotFoundError('harita bulunamadi: %s' % map_id)
        return directory

    def raw_pgm_path(self, map_id: str) -> Path:
        """Haritanin ham (degistirilmemis) PGM dosyasinin yolunu verir.

        Args:
            map_id: Harita kimligi.

        Returns:
            PGM dosya yolu.
        """
        return self._map_dir(map_id) / RAW_REVISION / MAP_IMAGE_NAME

    def _revision_dir(self, map_id: str, revision: str) -> Path:
        """Var olan bir revizyonun klasorunu verir.

        Args:
            map_id: Harita kimligi.
            revision: raw veya rNNNN.

        Returns:
            Klasor yolu.
        """
        if not is_revision_id(revision):
            raise StoreError('gecersiz revizyon: %s' % revision)
        map_dir = self._map_dir(map_id)
        if revision == RAW_REVISION:
            return map_dir / RAW_REVISION
        directory = map_dir / 'revisions' / revision
        if not (directory / MAP_YAML_NAME).is_file():
            raise NotFoundError('revizyon bulunamadi: %s' % revision)
        return directory

    def list_maps(self) -> list[dict]:
        """Yeni duzendeki haritalari listeler.

        Returns:
            Her harita icin kimlik, etkin revizyon ve revizyon sayisi.
        """
        maps = []
        for directory in sorted(self.store_dir.iterdir()):
            if not (directory / RAW_REVISION / MAP_YAML_NAME).is_file():
                continue
            if not MAP_ID_PATTERN.match(directory.name):
                continue
            maps.append({
                'id': directory.name,
                'active': self.get_active(directory.name),
                'revision_count': len(self._revision_numbers(directory)),
                'floor': self.get_floor(directory.name),
            })
        return maps

    def get_floor(self, map_id: str) -> str:
        """Haritaya girilmis bina katini verir.

        Args:
            map_id: Harita kimligi.

        Returns:
            Kat; girilmemisse bos.
        """
        path = self._map_dir(map_id) / FLOOR_NAME
        data = yaml.safe_load(path.read_text()) if path.is_file() else None
        return str((data or {}).get('floor', ''))

    def set_floor(self, map_id: str, floor: str) -> str:
        """Haritanin bina katini kaydeder; revizyonlara dokunmaz.

        Args:
            map_id: Harita kimligi.
            floor: Kat numarasi metni.

        Returns:
            Kaydedilen kat.
        """
        if not FLOOR_PATTERN.match(floor):
            raise StoreError('kat bir tam sayi olmali (ornek: 0, 2, -1)')
        with self._write_lock:
            write_yaml_atomic(self._map_dir(map_id) / FLOOR_NAME, {'floor': floor})
        return floor

    def map_directory(self, map_id: str) -> Path:
        """Var olan haritanin klasorunu verir (yayinlama icin).

        Args:
            map_id: Harita kimligi.

        Returns:
            Klasor.
        """
        return self._map_dir(map_id)

    def list_importable(self) -> list[str]:
        """maps_dir kokundeki eski bicimli harita YAML dosyalarini listeler.

        Returns:
            Dosya adlari (ornek: deneme_4.yaml).
        """
        return sorted(path.name for path in self.maps_dir.glob('*.yaml') if path.is_file())

    def _create_map_dir(self, map_id: str, meta: MapMeta, image: GrayImage,
                        source: dict) -> dict:
        """Yeni harita klasorunu raw revizyonuyla birlikte atomik olarak olusturur.

        Args:
            map_id: Yeni harita kimligi.
            meta: Harita metadatasi.
            image: Ilk goruntu.
            source: raw/source.yaml'a yazilacak kaynak bilgisi.

        Returns:
            Olusturulan haritanin ozeti.
        """
        validate_map_id(map_id)
        with self._write_lock:
            target = self.store_dir / map_id
            if target.exists():
                raise StoreError('bu adla bir harita zaten var: %s' % map_id)
            staging = Path(tempfile.mkdtemp(dir=self.store_dir, prefix='.tmp-'))
            try:
                raw_dir = staging / RAW_REVISION
                raw_dir.mkdir()
                save_map(raw_dir, meta, image)
                write_yaml_atomic(raw_dir / SOURCE_META_NAME, {**source, 'created': _now_iso()})
                (staging / 'revisions').mkdir()
                os.rename(staging, target)
            except BaseException:
                shutil.rmtree(staging, ignore_errors=True)
                raise
            self._write_active(map_id, RAW_REVISION)
        return {'id': map_id, 'active': RAW_REVISION, 'revision_count': 0}

    def import_map(self, source_name: str, map_id: str) -> dict:
        """Kokteki eski bicimli bir haritayi kopyalayarak yeni duzene alir.

        Args:
            source_name: maps_dir kokundeki YAML dosya adi.
            map_id: Yeni harita kimligi.

        Returns:
            Olusturulan haritanin ozeti.
        """
        if source_name not in self.list_importable():
            raise NotFoundError('ice aktarilacak dosya bulunamadi: %s' % source_name)
        meta, image = load_map(self.maps_dir / source_name)
        return self._create_map_dir(map_id, meta, image, {'imported_from': source_name})

    def create_blank(self, map_id: str, width_cells: int, height_cells: int,
                     resolution_m: float, fill_value: int) -> dict:
        """Elle cizim icin bos bir harita olusturur; origin haritayi sifir noktasinda ortalar.

        Args:
            map_id: Yeni harita kimligi.
            width_cells: Genislik [hucre].
            height_cells: Yukseklik [hucre].
            resolution_m: Hucre kenari [m/hucre].
            fill_value: Baslangic piksel degeri (0, 205 veya 254).

        Returns:
            Olusturulan haritanin ozeti.
        """
        if width_cells <= 0 or height_cells <= 0 or width_cells * height_cells > MAX_MAP_CELLS:
            raise StoreError('harita boyutu 1 ile %d hucre arasinda olmali' % MAX_MAP_CELLS)
        if resolution_m <= 0.0:
            raise StoreError('cozunurluk pozitif olmali')
        if not 0 <= fill_value <= 255:
            raise StoreError('dolgu degeri 0-255 araliginda olmali')
        origin = [-width_cells * resolution_m / 2.0, -height_cells * resolution_m / 2.0, 0.0]
        meta = MapMeta(resolution_m=resolution_m, origin=origin)
        pixels = bytes([fill_value]) * (width_cells * height_cells)
        image = GrayImage(width_cells, height_cells, pixels)
        return self._create_map_dir(map_id, meta, image, {'blank': True})

    def _revision_numbers(self, map_dir: Path) -> list[int]:
        """Haritadaki tamamlanmis revizyon numaralarini sirali verir.

        Args:
            map_dir: Harita klasoru.

        Returns:
            Artan sirali numaralar.
        """
        revisions_dir = map_dir / 'revisions'
        if not revisions_dir.is_dir():
            return []
        numbers = []
        for directory in revisions_dir.iterdir():
            match = REVISION_PATTERN.match(directory.name)
            if match and (directory / MAP_YAML_NAME).is_file():
                numbers.append(int(match.group(1)))
        return sorted(numbers)

    def latest_revision(self, map_id: str) -> str:
        """En son kaydedilen revizyonu verir.

        Args:
            map_id: Harita kimligi.

        Returns:
            rNNNN veya hic kayit yoksa raw.
        """
        numbers = self._revision_numbers(self._map_dir(map_id))
        return 'r%04d' % numbers[-1] if numbers else RAW_REVISION

    def list_revisions(self, map_id: str) -> list[dict]:
        """Haritanin tum revizyonlarini raw dahil eskiden yeniye listeler.

        Args:
            map_id: Harita kimligi.

        Returns:
            Her revizyonun revision.yaml icerigi.
        """
        map_dir = self._map_dir(map_id)
        source_path = map_dir / RAW_REVISION / SOURCE_META_NAME
        source = yaml.safe_load(source_path.read_text()) if source_path.is_file() else {}
        revisions = [{
            'revision': RAW_REVISION,
            'parent': None,
            'created': (source or {}).get('created'),
            'note': 'kaynak harita',
            'branched': False,
        }]
        for number in self._revision_numbers(map_dir):
            meta_path = map_dir / 'revisions' / ('r%04d' % number) / REVISION_META_NAME
            revisions.append(yaml.safe_load(meta_path.read_text()))
        return revisions

    def load_revision(self, map_id: str, revision: str) -> tuple[MapMeta, GrayImage]:
        """Bir revizyonun haritasini okur.

        Args:
            map_id: Harita kimligi.
            revision: raw veya rNNNN.

        Returns:
            Metadata ve goruntu.
        """
        return load_map(self._revision_dir(map_id, revision) / MAP_YAML_NAME)

    def load_zones(self, map_id: str, revision: str) -> dict:
        """Bir revizyonun bolge belgesini okur; yoksa bos belge verir.

        Args:
            map_id: Harita kimligi.
            revision: raw veya rNNNN.

        Returns:
            Denetlenmis bolge belgesi.
        """
        path = self._revision_dir(map_id, revision) / ZONES_NAME
        if not path.is_file():
            return empty_zones()
        return validate_zones(yaml.safe_load(path.read_text(encoding='utf-8')))

    def load_waypoints(self, map_id: str, revision: str) -> dict:
        """Bir revizyonun nokta belgesini okur; yoksa bos belge verir.

        Args:
            map_id: Harita kimligi.
            revision: raw veya rNNNN.

        Returns:
            Denetlenmis nokta belgesi.
        """
        path = self._revision_dir(map_id, revision) / WAYPOINTS_NAME
        if not path.is_file():
            return empty_waypoints()
        return validate_waypoints(yaml.safe_load(path.read_text(encoding='utf-8')))

    def save_revision(self, map_id: str, parent: str, image: GrayImage, note: str,
                      operations: list | dict, zones: dict | None = None,
                      edits: dict | None = None, canvas: dict | None = None,
                      waypoints: dict | None = None, realign: dict | None = None) -> dict:
        """Duzenlenmis goruntuyu yeni bir revizyon olarak kaydeder.

        Ust revizyon en son revizyon degilse (baska biri arada kaydetmisse) kayit yine
        yapilir ama branched=True ile isaretlenir; boylece hicbir is kaybolmaz.

        Args:
            map_id: Harita kimligi.
            parent: Duzenlemenin baslatildigi revizyon.
            image: Yeni goruntu; boyutu ust revizyonla ayni olmali.
            note: Kullanici notu.
            operations: Arayuzun kaydettigi cizim islemleri (gecmis icin saklanir).
            zones: Bolge belgesi; None ise ust revizyonun bolgeleri aynen tasinir.
            edits: Filtre / dogrulama kaydi (edits.json'a yazilir); None ise yazilmaz.
            canvas: Kirpma / genisletme: {x0, y0, width, height}, ust revizyonun hucre
                koordinatinda yeni tuvalin yeri (negatif veya tasan degerler genisletmedir).
                Verilirse goruntu boyutu bu boyutta olmali ve origin yeniden hesaplanir;
                dunya koordinati ayni kalir. None ise boyut ust revizyonla ayni olmali.
            waypoints: Nokta belgesi (map cercevesinde metre, kirpmadan etkilenmez);
                None ise ust revizyonun noktalari aynen tasinir.
            realign: Kat hizalamasinin kalici uygulanmasi: {origin: [x, y], transform:
                [x, y, yaw]}. Goruntu boyutu ust revizyondan farkli olabilir; yeni origin
                istemcinin hesapladigi degerdir, transform yalniz kayit icindir. canvas ile
                birlikte verilemez.

        Returns:
            Yeni revizyonun revision.yaml icerigi.

        Raises:
            ConflictError: Rapor kirmizi uyari tasiyor ve onay verilmemisse.
            StoreError: Yazilan harita yeniden okununca etiketler degisiyorsa (round-trip).
        """
        meta, parent_image = self.load_revision(map_id, parent)
        zones = self.load_zones(map_id, parent) if zones is None else validate_zones(zones)
        waypoints = (self.load_waypoints(map_id, parent) if waypoints is None
                     else validate_waypoints(waypoints))
        if canvas is not None and realign is not None:
            raise StoreError('canvas ve realign birlikte verilemez')
        if realign is not None:
            realign = self._check_realign(realign, image)
            meta = MapMeta(resolution_m=meta.resolution_m,
                           origin=[realign['origin'][0], realign['origin'][1], meta.origin[2]],
                           mode=meta.mode, occupied_thresh=meta.occupied_thresh,
                           free_thresh=meta.free_thresh)
        elif canvas is not None:
            canvas = self._check_canvas(canvas, image)
            meta = self._cropped_meta(meta, parent_image.height, canvas)
        elif (image.width, image.height) != (parent_image.width, parent_image.height):
            raise StoreError('goruntu boyutu ust revizyonla ayni olmali')
        note = str(note or '').strip()[:MAX_NOTE_LENGTH]
        edits_record = self._build_edits(map_id, parent, image, edits)
        if edits_record is not None and canvas is not None:
            edits_record['canvas'] = canvas
        revisions_dir = self._map_dir(map_id) / 'revisions'
        with self._write_lock:
            latest = self.latest_revision(map_id)
            numbers = self._revision_numbers(revisions_dir.parent)
            revision = 'r%04d' % ((numbers[-1] if numbers else 0) + 1)
            record = {
                'revision': revision,
                'parent': parent,
                'created': _now_iso(),
                'note': note,
                'branched': parent != latest,
            }
            if canvas is not None:
                record['canvas'] = {**canvas, 'parent_width': parent_image.width,
                                    'parent_height': parent_image.height}
            if realign is not None:
                record['realign'] = {**realign, 'parent_width': parent_image.width,
                                     'parent_height': parent_image.height}
            staging = Path(tempfile.mkdtemp(dir=revisions_dir, prefix='.tmp-'))
            try:
                save_map(staging, meta, image)
                self._verify_round_trip(staging, image)
                self._write_zones(staging, zones, meta, image)
                write_yaml_atomic(staging / WAYPOINTS_NAME, waypoints)
                (staging / OPERATIONS_NAME).write_text(json.dumps(operations))
                if edits_record is not None:
                    (staging / EDITS_NAME).write_text(
                        json.dumps(edits_record, indent=1, ensure_ascii=False), encoding='utf-8')
                write_yaml_atomic(staging / REVISION_META_NAME, record)
                os.rename(staging, revisions_dir / revision)
            except BaseException:
                shutil.rmtree(staging, ignore_errors=True)
                raise
        return record

    @staticmethod
    def _check_realign(realign, image: GrayImage) -> dict:
        """Hizalama uygulama tanimini dogrular.

        Args:
            realign: Istemcinin gonderdigi {origin: [x, y], transform: [x, y, yaw]}.
            image: Kaydedilecek goruntu.

        Returns:
            Yuvarlanmis, sonlu sayilardan olusan temiz tanim.

        Raises:
            StoreError: Alanlar eksik/sonlu degilse veya harita boyutu sinirdaysa.
        """
        if not isinstance(realign, dict):
            raise StoreError('realign bir nesne olmali')
        clean = {}
        for key, length in (('origin', 2), ('transform', 3)):
            value = realign.get(key)
            if (not isinstance(value, list) or len(value) != length
                    or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                               and math.isfinite(v) for v in value)):
                raise StoreError('realign.%s %d sonlu sayidan olusan liste olmali' % (key, length))
            clean[key] = [round(float(v), 6) for v in value]
        if image.width <= 0 or image.height <= 0 or image.width * image.height > MAX_MAP_CELLS:
            raise StoreError('harita boyutu 1 ile %d hucre arasinda olmali' % MAX_MAP_CELLS)
        return clean

    @staticmethod
    def _check_canvas(canvas, image: GrayImage) -> dict:
        """Kirpma/genisletme tanimini dogrular.

        Args:
            canvas: Istemcinin gonderdigi {x0, y0, width, height}.
            image: Kaydedilecek goruntu.

        Returns:
            Tam sayilardan olusan temiz tanim.

        Raises:
            StoreError: Alan tam sayi degilse, boyut uyusmuyorsa veya sinir asiliyorsa.
        """
        if not isinstance(canvas, dict):
            raise StoreError('canvas bir nesne olmali')
        clean = {}
        for key in ('x0', 'y0', 'width', 'height'):
            value = canvas.get(key)
            if isinstance(value, bool) or not isinstance(value, int):
                raise StoreError('canvas.%s tam sayi olmali' % key)
            clean[key] = value
        if (clean['width'], clean['height']) != (image.width, image.height):
            raise StoreError('canvas boyutu goruntu boyutuyla ayni olmali')
        if clean['width'] <= 0 or clean['height'] <= 0 or \
                clean['width'] * clean['height'] > MAX_MAP_CELLS:
            raise StoreError('harita boyutu 1 ile %d hucre arasinda olmali' % MAX_MAP_CELLS)
        return clean

    @staticmethod
    def _cropped_meta(meta: MapMeta, parent_height: int, canvas: dict) -> MapMeta:
        """Yeni tuvalin origin'ini hesaplar; hicbir hucrenin dunya koordinati degismez.

        Sol-alt hucre dunya konumu: x = origin_x + x0 * res, y = origin_y +
        (parent_height - (y0 + height)) * res (satir 0 haritanin ustundedir).

        Args:
            meta: Ust revizyonun metadatasi.
            parent_height: Ust revizyonun yuksekligi [hucre].
            canvas: Dogrulanmis tuval tanimi.

        Returns:
            Yeni origin'li metadata (diger alanlar ayni).
        """
        resolution = meta.resolution_m
        origin = [
            meta.origin[0] + canvas['x0'] * resolution,
            meta.origin[1] + (parent_height - (canvas['y0'] + canvas['height'])) * resolution,
            meta.origin[2],
        ]
        return MapMeta(resolution_m=resolution, origin=[round(v, 6) for v in origin],
                       mode=meta.mode, occupied_thresh=meta.occupied_thresh,
                       free_thresh=meta.free_thresh)

    def _build_edits(self, map_id: str, parent: str, image: GrayImage,
                     edits: dict | None) -> dict | None:
        """Gelen filtre kaydini denetler ve edits.json icerigini hazirlar.

        Args:
            map_id: Harita kimligi.
            parent: Ust revizyon.
            image: Kaydedilecek goruntu.
            edits: Tarayicinin gonderdigi kayit; None ise kayit yazilmaz.

        Returns:
            Sunucu alanlariyla (hash, tarih) zenginlestirilmis kayit veya None.

        Raises:
            ConflictError: Kirmizi rapor onaysizsa.
        """
        if edits is None:
            return None
        if not isinstance(edits, dict):
            raise StoreError('edits bir nesne olmali')
        try:
            encoded = json.dumps(edits)
        except (TypeError, ValueError) as error:
            raise StoreError('edits JSON olarak yazilamiyor') from error
        if len(encoded) > MAX_EDITS_BYTES:
            raise StoreError('edits cok buyuk')
        report = edits.get('report')
        if isinstance(report, dict) and report.get('red') and not edits.get('approved_red'):
            raise ConflictError(
                'Raporda kirmizi uyari var; kaydetmek icin acik onay gerekir (approved_red)')
        raw_pgm = self._map_dir(map_id) / RAW_REVISION / MAP_IMAGE_NAME
        return {
            'version': 1,
            'created': _now_iso(),
            'parent': parent,
            'raw_pgm_sha256': hashlib.sha256(raw_pgm.read_bytes()).hexdigest(),
            'saved_pixels_sha256': hashlib.sha256(image.pixels).hexdigest(),
            **edits,
        }

    @staticmethod
    def _verify_round_trip(directory: Path, image: GrayImage) -> None:
        """Yazilan haritayi yeniden okuyup her hucrenin etiketinin ayni kaldigini denetler.

        Args:
            directory: Hazirlanan revizyon klasoru (map.yaml + map.pgm yazilmis).
            image: Yazilmasi beklenen goruntu.

        Raises:
            StoreError: Herhangi bir hucrenin etiketi degismisse.
        """
        meta, reloaded = load_map(directory / MAP_YAML_NAME)
        if (reloaded.width, reloaded.height) != (image.width, image.height) or \
                trinary_labels(reloaded.pixels, meta) != trinary_labels(image.pixels, meta):
            raise StoreError('round-trip testi basarisiz: yazilan harita beklenenle ayni degil')

    def load_edits_summary(self, map_id: str, revision: str) -> dict | None:
        """Revizyonun edits.json'undan etkinlestirme uyarisi icin kisa ozet verir.

        Args:
            map_id: Harita kimligi.
            revision: raw veya rNNNN.

        Returns:
            level, red ve approved_red alanlari; kayit yoksa None.
        """
        path = self._revision_dir(map_id, revision) / EDITS_NAME
        if not path.is_file():
            return None
        record = json.loads(path.read_text(encoding='utf-8'))
        report = record.get('report') or {}
        return {'level': report.get('level'), 'red': bool(report.get('red')),
                'approved_red': bool(record.get('approved_red'))}

    @staticmethod
    def _write_zones(directory: Path, zones: dict, meta: MapMeta, image: GrayImage) -> None:
        """Bolge belgesini ve her katmanin maskesini revizyon klasorune yazar.

        Args:
            directory: Hazirlanan revizyon klasoru.
            zones: Denetlenmis bolge belgesi.
            meta: Harita metadatasi.
            image: Harita goruntusu (boyut icin).
        """
        write_yaml_atomic(directory / ZONES_NAME, zones)
        if not zones['layers']:
            return
        masks_dir = directory / MASKS_DIR_NAME
        masks_dir.mkdir()
        for layer in zones['layers']:
            mask = rasterize_layer(layer, meta, image.width, image.height)
            save_map(masks_dir, mask_meta(meta), mask, stem=layer['id'])

    def get_active(self, map_id: str) -> str | None:
        """Etkin revizyonu verir.

        Args:
            map_id: Harita kimligi.

        Returns:
            Revizyon kimligi veya kayit yoksa None.
        """
        path = self.store_dir / validate_map_id(map_id) / ACTIVE_NAME
        if not path.is_file():
            return None
        data = yaml.safe_load(path.read_text()) or {}
        return data.get('revision')

    def _write_active(self, map_id: str, revision: str) -> None:
        """active.yaml, Nav2 icin map.yaml ve gecmis kaydini yazar; kilit altinda cagrilir.

        Args:
            map_id: Harita kimligi.
            revision: Etkinlestirilecek revizyon.
        """
        map_dir = self.store_dir / map_id
        revision_dir = self._revision_dir(map_id, revision)
        relative_dir = revision_dir.relative_to(map_dir)
        nav_yaml = yaml.safe_load((revision_dir / MAP_YAML_NAME).read_text())
        nav_yaml['image'] = str(relative_dir / MAP_IMAGE_NAME)
        write_yaml_atomic(map_dir / MAP_YAML_NAME, nav_yaml)
        self._write_active_masks(map_dir, revision_dir)
        self._write_active_waypoints(map_dir, revision_dir)
        activated = _now_iso()
        write_yaml_atomic(map_dir / ACTIVE_NAME, {'revision': revision, 'activated': activated})
        log_path = map_dir / ACTIVATION_LOG_NAME
        history = yaml.safe_load(log_path.read_text()) if log_path.is_file() else None
        history = (history or []) + [{'revision': revision, 'activated': activated}]
        write_yaml_atomic(log_path, history)

    @staticmethod
    def _write_active_waypoints(map_dir: Path, revision_dir: Path) -> None:
        """Etkin revizyonun nokta belgesini harita klasorune sabit yolla kopyalar.

        Navigasyon tarafi revizyon klasorunu bilmeden <harita>/waypoints.yaml'i okur;
        etkin revizyonda nokta yoksa eski kopya silinir.

        Args:
            map_dir: Harita klasoru.
            revision_dir: Etkinlestirilen revizyon klasoru.
        """
        source = revision_dir / WAYPOINTS_NAME
        target = map_dir / WAYPOINTS_NAME
        if not source.is_file():
            target.unlink(missing_ok=True)
            return
        document = yaml.safe_load(source.read_text(encoding='utf-8'))
        write_yaml_atomic(target, validate_waypoints(document))

    @staticmethod
    def _write_active_masks(map_dir: Path, revision_dir: Path) -> None:
        """Etkin revizyonun maskelerine isaret eden Nav2 YAML'larini ve dizini yazar.

        masks/ altindaki YAML'lar yalnizca isaretcidir (veri revizyon klasorundedir);
        etkin revizyonda olmayan katmanin isaretcisi silinir ki Nav2 eski maskeyi
        yuklemesin. Revizyonlardaki maskelere dokunulmaz.

        Args:
            map_dir: Harita klasoru.
            revision_dir: Etkinlestirilen revizyon klasoru.
        """
        zones_path = revision_dir / ZONES_NAME
        zones = (validate_zones(yaml.safe_load(zones_path.read_text(encoding='utf-8')))
                 if zones_path.is_file() else empty_zones())
        pointer_dir = map_dir / MASKS_DIR_NAME
        pointer_dir.mkdir(exist_ok=True)
        index = []
        for layer in zones['layers']:
            source = revision_dir / MASKS_DIR_NAME / (layer['id'] + '.yaml')
            mask_yaml = yaml.safe_load(source.read_text())
            relative = os.path.relpath(source.parent / mask_yaml['image'], pointer_dir)
            mask_yaml['image'] = relative
            write_yaml_atomic(pointer_dir / (layer['id'] + '.yaml'), mask_yaml)
            index.append({
                'id': layer['id'], 'name': layer['name'], 'mask_value': layer['mask_value'],
                'properties': layer['properties'], 'yaml': layer['id'] + '.yaml',
                'zone_count': len(layer['zones']),
            })
        keep = {entry['yaml'] for entry in index} | {MASK_INDEX_NAME}
        for stale in pointer_dir.glob('*.yaml'):
            if stale.name not in keep:
                stale.unlink()
        write_yaml_atomic(pointer_dir / MASK_INDEX_NAME, {'layers': index})

    def set_active(self, map_id: str, revision: str) -> dict:
        """Bir revizyonu etkin yapar; Nav2'nin okudugu map.yaml ona isaret eder.

        Args:
            map_id: Harita kimligi.
            revision: raw veya rNNNN.

        Returns:
            Etkin revizyon ve Nav2 YAML yolu.
        """
        self._revision_dir(map_id, revision)
        with self._write_lock:
            self._write_active(map_id, revision)
        return {'revision': revision, 'nav_yaml': str(self.store_dir / map_id / MAP_YAML_NAME)}
