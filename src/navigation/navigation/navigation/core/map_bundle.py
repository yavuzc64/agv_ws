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

"""Navigasyonun okudugu yayinlanmis harita paketi: editorden yayinlama ve yukleme (ROS'suz).

Harita editoru kendi calisma alaninda (maps/map_editor/maps/<id>/, git disinda) revizyon tutar.
Navigasyon bu alani gormez; yalniz publish_map ile yayinlanmis pakete (maps/nav/<map_id>/)
bakar. Paket, editordeki bir revizyonun salt okunur anlik goruntusudur ve dosya ozetleriyle
kaynagina baglidir. Bicim ve is akisi: docs/HARITA_YAYINLAMA.md, plan Faz 17.

Paket dosyalari:
    manifest.yaml   surum, harita kimligi, kat, kaynak, dosya ozetleri, katman rolleri
    map.yaml/.pgm   Nav2 haritasi
    keepout.yaml/.pgm   purpose=keepout katmanlarinin birlesimi (yoksa dosya da yok)
    speed.yaml/.pgm     purpose=speed_limit katmanlarinin birlesimi (yoksa dosya da yok)
    zones.yaml      purpose=safe bolgeleri (genis mod ve hiz artisi)
    addresses.yaml  type=goal noktalari
    gates.yaml      purpose=gate bolgeleri ve iki ucu (type=via, properties.gate / properties.end)
"""

from dataclasses import dataclass, field
import hashlib
import math
import os
from pathlib import Path
import shutil
from typing import Dict, List, Optional, Tuple

import yaml

BUNDLE_VERSION = 1
MANIFEST_NAME = 'manifest.yaml'
MAP_YAML_NAME = 'map.yaml'
MAP_IMAGE_NAME = 'map.pgm'
ZONES_NAME = 'zones.yaml'
ADDRESSES_NAME = 'addresses.yaml'
GATES_NAME = 'gates.yaml'
MASK_ROLES = ('keepout', 'speed')
ZONE_ROLES = ('fast', 'gate')
ROLES = MASK_ROLES + ZONE_ROLES
# Katmanin ne ise yaradigi editorle ortak tek etiketten, properties.purpose'tan okunur. Degerler
# editor sablonlarininkidir (keepout, speed_limit, safe); gate icin sablon yoktur, elle yazilir.
PURPOSE_ROLES = {'keepout': 'keepout', 'speed_limit': 'speed', 'safe': 'fast', 'gate': 'gate'}
RAW_REVISION = 'raw'
GATE_END_NAMES = ('a', 'b')
DEFAULT_GATE_REACH_M = 3.0
DEFAULT_GATE_LATERAL_M = 2.0
MAX_SUPPORTED_MAXVAL = 255
# Editorun sabit dosya adlari (src/web/map_editor core/store.py); navigasyon editor koduna
# bagimli olmasin diye burada yinelenir ve testte gercek editor ciktisiyla denetlenir.
EDITOR_ACTIVE_NAME = 'active.yaml'
EDITOR_ZONES_NAME = 'zones.yaml'
EDITOR_WAYPOINTS_NAME = 'waypoints.yaml'
EDITOR_MASKS_DIR = 'masks'
EDITOR_REVISIONS_DIR = 'revisions'


class BundleError(ValueError):
    """Paket yayinlanamadiginda ya da yuklenemediginde atilir; mesaj kullaniciya gosterilir."""


@dataclass
class Address:
    """Haritada isaretli bir varis noktasi.

    Attributes:
        address_id: Editordeki nokta kimligi.
        name: Gorunen ad.
        room: Oda numarasi (tablet girisi); yoksa bos.
        x_m: map cercevesinde x [m].
        y_m: map cercevesinde y [m].
        yaw_rad: map cercevesinde yon [rad].
        map_id: Adresin ait oldugu harita.
        floor: Adresin ait oldugu kat.
    """

    address_id: str
    name: str
    room: str
    x_m: float
    y_m: float
    yaw_rad: float
    map_id: str
    floor: str

    @property
    def global_id(self) -> str:
        """Haritalar arasi tekil kimlik: <map_id>/<id>."""
        return f'{self.map_id}/{self.address_id}'


@dataclass
class Gate:
    """Iki yonlu gecit: bolge cokgeni ve iki ucu.

    Attributes:
        gate_id: Editordeki bolge kimligi.
        name: Gorunen ad.
        polygon: map cercevesinde kose listesi [[x, y], ...] [m].
        end_a: A ucu (x, y, yaw).
        end_b: B ucu (x, y, yaw).
        width_m: Kapi genisligi [m]; bilinmiyorsa 0.
        room_side: Hedefin odada sayildigi taraf, a ya da b (hedef bu tarafin bolgesindeyse
            gecitten girilir).
        reach_m: Oda bolgesinin gecit ekseni boyunca uzunlugu [m].
        lateral_m: Oda bolgesinin eksenin iki yanina uzanan yarim genisligi [m].
    """

    gate_id: str
    name: str
    polygon: List[List[float]]
    end_a: Tuple[float, float, float]
    end_b: Tuple[float, float, float]
    width_m: float
    room_side: str = 'b'
    reach_m: float = 3.0
    lateral_m: float = 2.0


@dataclass
class FastZone:
    """Genis mod ve hiz artisina izin verilen bolge.

    Attributes:
        zone_id: Bolge kimligi.
        name: Gorunen ad.
        polygon: map cercevesinde kose listesi [[x, y], ...] [m].
        properties: Editordeki serbest ozellikler.
    """

    zone_id: str
    name: str
    polygon: List[List[float]]
    properties: dict = field(default_factory=dict)


@dataclass
class MapBundle:
    """Yuklenmis, dogrulanmis harita paketi.

    Attributes:
        map_id: Harita kimligi.
        floor: Kat.
        directory: Paket klasoru.
        bundle_sha: Tum dosya ozetlerinden uretilen paket ozeti.
        map_yaml: Nav2 harita .yaml yolu.
        keepout_yaml: Keepout maskesi .yaml yolu; yoksa bos.
        speed_yaml: Hiz maskesi .yaml yolu; yoksa bos.
        addresses: Adres tablosu.
        gates: Gecitler.
        fast_zones: Hizli bolgeler.
    """

    map_id: str
    floor: str
    directory: str
    bundle_sha: str
    map_yaml: str
    keepout_yaml: str = ''
    speed_yaml: str = ''
    addresses: List[Address] = field(default_factory=list)
    gates: List[Gate] = field(default_factory=list)
    fast_zones: List[FastZone] = field(default_factory=list)

    @property
    def map_key(self) -> str:
        """Kayitli poz anahtari: harita kimligi ve paket ozeti."""
        return f'{self.map_id}@{self.bundle_sha[:12]}'


@dataclass
class PublishResult:
    """Yayinlama sonucu.

    Attributes:
        directory: Yazilan paket klasoru.
        bundle_sha: Paket ozeti.
        warnings: Kullaniciya gosterilecek uyarilar (rolu olmayan katman gibi).
    """

    directory: str
    bundle_sha: str
    warnings: List[str] = field(default_factory=list)


def read_pgm(path: Path) -> Tuple[int, int, bytes]:
    """8 bit ikili PGM (P5) dosyasini okur.

    Args:
        path: Dosya yolu.

    Returns:
        (genislik, yukseklik, pikseller).

    Raises:
        BundleError: Dosya P5 ve 8 bit degilse ya da eksikse.
    """
    data = Path(path).read_bytes()
    tokens: List[bytes] = []
    position = 0
    while len(tokens) < 4:
        line_end = data.find(b'\n', position)
        if line_end < 0:
            raise BundleError(f'PGM basligi eksik: {path}')
        tokens += data[position:line_end].split(b'#')[0].split()
        position = line_end + 1
    if tokens[0] != b'P5' or int(tokens[3]) != MAX_SUPPORTED_MAXVAL:
        raise BundleError(f'yalniz 8 bit ikili PGM (P5) desteklenir: {path}')
    width, height = int(tokens[1]), int(tokens[2])
    pixels = data[position:position + width * height]
    if len(pixels) != width * height:
        raise BundleError(f'PGM piksel verisi eksik: {path}')
    return width, height, pixels


def write_pgm(path: Path, width: int, height: int, pixels: bytes) -> None:
    """8 bit ikili PGM (P5) dosyasi yazar.

    Args:
        path: Hedef dosya.
        width: Sutun sayisi.
        height: Satir sayisi.
        pixels: width * height piksel.
    """
    Path(path).write_bytes(b'P5\n%d %d\n%d\n' % (width, height, MAX_SUPPORTED_MAXVAL) + pixels)


def merge_masks(images: List[Tuple[int, int, bytes]]) -> Tuple[int, int, bytes]:
    """Scale kipindeki maskeleri en buyuk maske degerini alarak birlestirir.

    Scale kipinde dolu hucre kucuk piksel demektir (255 = bos); bu yuzden piksel bazinda
    en kucuk deger en buyuk maske degerine karsilik gelir.

    Args:
        images: Ayni boyutta (genislik, yukseklik, pikseller) listesi (bos olmamali).

    Returns:
        Birlesmis maske.

    Raises:
        BundleError: Boyutlar ayni degilse.
    """
    width, height, merged = images[0]
    merged = bytearray(merged)
    for other_width, other_height, pixels in images[1:]:
        if (other_width, other_height) != (width, height):
            raise BundleError('maske boyutlari ayni degil')
        for index, value in enumerate(pixels):
            if value < merged[index]:
                merged[index] = value
    return width, height, bytes(merged)


def yaw_from_pose(pose: dict) -> float:
    """PoseStamped.pose duzenindeki kuaterniyondan z etrafindaki yonu cikarir.

    Args:
        pose: Editorun pose sozlugu (orientation z ve w).

    Returns:
        Yon [rad], (-pi, pi].
    """
    orientation = pose['orientation']
    return math.atan2(2.0 * orientation['w'] * orientation['z'],
                      1.0 - 2.0 * orientation['z'] ** 2)


def _sha256_file(path: Path) -> str:
    """Dosyanin SHA-256 ozetini dondurur.

    Args:
        path: Dosya yolu.

    Returns:
        Onaltilik ozet.
    """
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _bundle_sha(files: Dict[str, str]) -> str:
    """Dosya ozetlerinden tek paket ozeti uretir.

    Args:
        files: Dosya adi -> ozet.

    Returns:
        Onaltilik ozet.
    """
    text = ''.join(f'{name}:{files[name]}\n' for name in sorted(files))
    return hashlib.sha256(text.encode()).hexdigest()


def _load_yaml(path: Path, default=None):
    """YAML dosyasini okur; yoksa varsayilani dondurur.

    Args:
        path: Dosya yolu.
        default: Dosya yokken donecek deger.

    Returns:
        Dosya icerigi ya da varsayilan.
    """
    if not Path(path).is_file():
        return default
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


def _write_yaml(path: Path, data) -> None:
    """Veriyi YAML olarak yazar.

    Args:
        path: Hedef dosya.
        data: Yazilacak veri.
    """
    Path(path).write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True),
                          encoding='utf-8')


def _revision_directory(editor_map_dir: Path, revision: Optional[str]) -> Tuple[Path, str]:
    """Yayinlanacak revizyon klasorunu bulur; verilmezse editorun etkin revizyonunu alir.

    Args:
        editor_map_dir: Editorun harita klasoru (.../maps/<id>).
        revision: raw ya da rNNNN; None ise active.yaml.

    Returns:
        (revizyon klasoru, revizyon adi).

    Raises:
        BundleError: Revizyon bulunamazsa.
    """
    if revision is None:
        active = _load_yaml(editor_map_dir / EDITOR_ACTIVE_NAME, {}) or {}
        revision = active.get('revision')
        if not revision:
            raise BundleError(f'etkin revizyon yok ({editor_map_dir}); --revision verin')
    directory = (editor_map_dir / RAW_REVISION if revision == RAW_REVISION
                 else editor_map_dir / EDITOR_REVISIONS_DIR / revision)
    if not (directory / MAP_YAML_NAME).is_file():
        raise BundleError(f'revizyon bulunamadi: {directory}')
    return directory, revision


def _layer_role(layer: dict) -> Optional[str]:
    """Katmanin properties.purpose etiketini paket rolune cevirir.

    Args:
        layer: Editor katmani.

    Returns:
        Rol; etiket yoksa None.

    Raises:
        BundleError: Etiket taninmiyorsa.
    """
    purpose = (layer.get('properties') or {}).get('purpose')
    if purpose is None or purpose == '':
        return None
    if purpose not in PURPOSE_ROLES:
        valid = ', '.join(PURPOSE_ROLES)
        raise BundleError(
            f"katman '{layer['id']}' purpose taninmiyor: {purpose!r} (gecerli: {valid})")
    return PURPOSE_ROLES[purpose]


def _write_role_mask(revision_dir: Path, layers: List[dict], map_size: Tuple[int, int],
                     out_dir: Path, role: str) -> None:
    """Bir rolun katmanlarini tek maskede birlestirip paket klasorune yazar.

    Args:
        revision_dir: Editor revizyon klasoru.
        layers: Bu role ait katmanlar (bos olmamali).
        map_size: Haritanin (genislik, yukseklik) boyutu.
        out_dir: Paket klasoru.
        role: keepout ya da speed.

    Raises:
        BundleError: Maske dosyasi yoksa ya da boyutu haritadan farkliysa.
    """
    images = []
    for layer in layers:
        path = revision_dir / EDITOR_MASKS_DIR / (layer['id'] + '.pgm')
        if not path.is_file():
            raise BundleError(f"katman '{layer['id']}' maskesi yok: {path}")
        images.append(read_pgm(path))
    width, height, pixels = merge_masks(images)
    if (width, height) != map_size:
        raise BundleError(f'{role} maskesi harita boyutunda degil')
    template = _load_yaml(revision_dir / EDITOR_MASKS_DIR / (layers[0]['id'] + '.yaml'))
    template['image'] = f'{role}.pgm'
    write_pgm(out_dir / f'{role}.pgm', width, height, pixels)
    _write_yaml(out_dir / f'{role}.yaml', template)


def _polygon_list(polygon) -> List[List[float]]:
    """Cokgeni duz sayi listesine cevirir.

    Args:
        polygon: Editor cokgeni.

    Returns:
        [[x, y], ...].
    """
    return [[float(point[0]), float(point[1])] for point in polygon]


def _build_addresses(waypoints: List[dict], map_id: str, floor: str) -> List[dict]:
    """type=goal noktalarindan adres kayitlari uretir.

    Args:
        waypoints: Editor nokta listesi.
        map_id: Harita kimligi.
        floor: Kat.

    Returns:
        Adres sozlukleri.
    """
    addresses = []
    for waypoint in waypoints:
        if waypoint.get('type') != 'goal':
            continue
        position = waypoint['pose']['position']
        properties = waypoint.get('properties') or {}
        addresses.append({
            'id': waypoint['id'], 'name': waypoint.get('name') or waypoint['id'],
            'room': str(properties.get('room', '')),
            'x': float(position['x']), 'y': float(position['y']),
            'yaw': yaw_from_pose(waypoint['pose']), 'map_id': map_id, 'floor': floor})
    return addresses


def _collect_gate_ends(waypoints: List[dict], gate_ids: List[str]) -> Dict[str, dict]:
    """type=via noktalarindan her gecidin A ve B uclarini toplar.

    Args:
        waypoints: Editor nokta listesi.
        gate_ids: Gecit bolgesi kimlikleri.

    Returns:
        Gecit kimligi -> {'a': nokta, 'b': nokta}.

    Raises:
        BundleError: Uc bilinmeyen gecide aitse, tekrarlaniyorsa ya da eksikse.
    """
    ends: Dict[str, dict] = {gate_id: {} for gate_id in gate_ids}
    for waypoint in waypoints:
        properties = waypoint.get('properties') or {}
        if waypoint.get('type') != 'via' or 'gate' not in properties:
            continue
        gate_id, end = properties['gate'], str(properties.get('end', '')).lower()
        if gate_id not in ends:
            raise BundleError(f"nokta '{waypoint['id']}' bilinmeyen gecide bagli: {gate_id}")
        if end not in GATE_END_NAMES:
            raise BundleError(f"nokta '{waypoint['id']}' properties.end a ya da b olmali")
        if end in ends[gate_id]:
            raise BundleError(f"gecit '{gate_id}' icin '{end}' ucu birden fazla")
        ends[gate_id][end] = waypoint
    for gate_id, pair in ends.items():
        if len(pair) != len(GATE_END_NAMES):
            raise BundleError(f"gecit '{gate_id}' icin A ve B uc noktalari tam degil")
    return ends


def _build_gates(gate_layers: List[dict], waypoints: List[dict]) -> List[dict]:
    """Gecit katmanlarindaki bolgelerden gecit kayitlari uretir.

    Args:
        gate_layers: role=gate olan katmanlar.
        waypoints: Editor nokta listesi.

    Returns:
        Gecit sozlukleri.
    """
    zones = [zone for layer in gate_layers for zone in layer['zones']]
    ends = _collect_gate_ends(waypoints, [zone['id'] for zone in zones])
    gates = []
    for zone in zones:
        pair = ends[zone['id']]
        properties = zone.get('properties') or {}
        room_side = str(properties.get('room_side', 'b')).lower()
        if room_side not in GATE_END_NAMES:
            raise BundleError(f"gecit '{zone['id']}' room_side a ya da b olmali: {room_side!r}")
        record = {'id': zone['id'], 'name': zone.get('name') or zone['id'],
                  'polygon': _polygon_list(zone['polygon']),
                  'width_m': float(properties.get('width_m', 0.0)),
                  'room_side': room_side,
                  'reach_m': float(properties.get('reach_m', DEFAULT_GATE_REACH_M)),
                  'lateral_m': float(properties.get('lateral_m', DEFAULT_GATE_LATERAL_M))}
        for end in GATE_END_NAMES:
            position = pair[end]['pose']['position']
            record[end] = {'x': float(position['x']), 'y': float(position['y']),
                           'yaw': yaw_from_pose(pair[end]['pose'])}
        gates.append(record)
    return gates


def _build_fast_zones(fast_layers: List[dict]) -> List[dict]:
    """role=fast katmanlarindaki bolgeleri kayda cevirir.

    Args:
        fast_layers: role=fast olan katmanlar.

    Returns:
        Bolge sozlukleri.
    """
    return [{'id': zone['id'], 'name': zone.get('name') or zone['id'],
             'polygon': _polygon_list(zone['polygon']),
             'properties': dict(zone.get('properties') or {})}
            for layer in fast_layers for zone in layer['zones']]


def publish_bundle(editor_map_dir: Path, map_id: str, floor: str, out_root: Path,
                   revision: Optional[str] = None) -> PublishResult:
    """Editorun bir revizyonunu navigasyon paketi olarak yayinlar.

    Paket once gecici klasore yazilir, sonra yerine konur; yayin yarida kesilirse eski paket
    bozulmaz. Rolu olmayan katman yayinlanmaz ve uyari verilir.

    Args:
        editor_map_dir: Editorun harita klasoru (.../map_editor/maps/<editor_id>).
        map_id: Yayinlanacak paketin kimligi (klasor adi).
        floor: Kat.
        out_root: Paketlerin kok klasoru (maps/nav).
        revision: raw ya da rNNNN; None ise editorun etkin revizyonu.

    Returns:
        Klasor, paket ozeti ve uyarilar.

    Raises:
        BundleError: Editor verisi gecersizse ya da tutarsizsa.
    """
    editor_map_dir, out_root = Path(editor_map_dir), Path(out_root)
    revision_dir, revision = _revision_directory(editor_map_dir, revision)
    zones = _load_yaml(revision_dir / EDITOR_ZONES_NAME, {'layers': []}) or {'layers': []}
    waypoints = (_load_yaml(revision_dir / EDITOR_WAYPOINTS_NAME, {'waypoints': []})
                 or {'waypoints': []})['waypoints']
    layers_by_role: Dict[str, List[dict]] = {role: [] for role in ROLES}
    warnings = []
    for layer in zones.get('layers', []):
        role = _layer_role(layer)
        if role is None:
            warnings.append(f"katman '{layer['id']}' purpose etiketi yok, yayinlanmadi")
        else:
            layers_by_role[role].append(layer)
    staging = out_root / f'.{map_id}.tmp'
    shutil.rmtree(staging, ignore_errors=True)
    staging.mkdir(parents=True)
    try:
        roles = _write_bundle_files(revision_dir, staging, layers_by_role, waypoints,
                                    map_id, floor)
        files = {name: _sha256_file(staging / name) for name in sorted(os.listdir(staging))}
        sha = _bundle_sha(files)
        _write_yaml(staging / MANIFEST_NAME, {
            'version': BUNDLE_VERSION, 'map_id': map_id, 'floor': floor,
            'source': {'editor_map': editor_map_dir.name, 'revision': revision},
            'bundle_sha': sha, 'files': files, 'roles': roles})
    except Exception:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    target = out_root / map_id
    previous = out_root / f'.{map_id}.old'
    shutil.rmtree(previous, ignore_errors=True)
    if target.exists():
        target.rename(previous)
    staging.rename(target)
    shutil.rmtree(previous, ignore_errors=True)
    return PublishResult(str(target), sha, warnings)


def _write_bundle_files(revision_dir: Path, out_dir: Path, layers_by_role: Dict[str, List[dict]],
                        waypoints: List[dict], map_id: str, floor: str) -> Dict[str, List[str]]:
    """Harita, maske ve tablo dosyalarini paket klasorune yazar.

    Args:
        revision_dir: Editor revizyon klasoru.
        out_dir: Paket klasoru (gecici).
        layers_by_role: Role gore katmanlar.
        waypoints: Editor nokta listesi.
        map_id: Harita kimligi.
        floor: Kat.

    Returns:
        Rol -> katman kimlikleri (manifest icin).
    """
    map_yaml = _load_yaml(revision_dir / MAP_YAML_NAME)
    map_yaml['image'] = MAP_IMAGE_NAME
    width, height, pixels = read_pgm(revision_dir / MAP_IMAGE_NAME)
    write_pgm(out_dir / MAP_IMAGE_NAME, width, height, pixels)
    _write_yaml(out_dir / MAP_YAML_NAME, map_yaml)
    for role in MASK_ROLES:
        if layers_by_role[role]:
            _write_role_mask(revision_dir, layers_by_role[role], (width, height), out_dir, role)
    _write_yaml(out_dir / ZONES_NAME, {'fast': _build_fast_zones(layers_by_role['fast'])})
    addresses = _build_addresses(waypoints, map_id, floor)
    _write_yaml(out_dir / ADDRESSES_NAME, {'addresses': addresses})
    _write_yaml(out_dir / GATES_NAME, {'gates': _build_gates(layers_by_role['gate'], waypoints)})
    return {role: [layer['id'] for layer in layers] for role, layers in layers_by_role.items()}


def _read_manifest(directory: Path) -> dict:
    """Manifest'i okur ve surumunu denetler.

    Args:
        directory: Paket klasoru.

    Returns:
        Manifest sozlugu.

    Raises:
        BundleError: Dosya yoksa ya da surum desteklenmiyorsa.
    """
    manifest = _load_yaml(directory / MANIFEST_NAME)
    if not isinstance(manifest, dict):
        raise BundleError(f'harita paketi yok ya da bozuk: {directory}')
    if manifest.get('version') != BUNDLE_VERSION:
        raise BundleError(f"paket surumu desteklenmiyor: {manifest.get('version')}")
    return manifest


def _verify_files(directory: Path, manifest: dict) -> None:
    """Paket dosyalarinin ozetlerini manifest ile karsilastirir.

    Args:
        directory: Paket klasoru.
        manifest: Manifest sozlugu.

    Raises:
        BundleError: Dosya eksik ya da degismisse.
    """
    for name, expected in manifest['files'].items():
        path = directory / name
        if not path.is_file():
            raise BundleError(f'paket dosyasi eksik: {path}')
        if _sha256_file(path) != expected:
            raise BundleError(f'paket dosyasi degismis (ozet uymuyor): {path}; yeniden yayinlayin')


def load_bundle(maps_root: str, map_id: str, verify: bool = True) -> MapBundle:
    """Yayinlanmis paketi okur, dogrular ve yollarini mutlak yapar.

    Args:
        maps_root: Paketlerin kok klasoru (maps/nav); ~ acilir.
        map_id: Harita kimligi.
        verify: True ise dosya ozetleri manifest ile karsilastirilir.

    Returns:
        Yuklenmis paket.

    Raises:
        BundleError: Paket yok, bozuk ya da tutarsizsa.
    """
    directory = Path(os.path.expanduser(maps_root)) / map_id
    manifest = _read_manifest(directory)
    if manifest['map_id'] != map_id:
        raise BundleError(f"manifest harita kimligi uymuyor: {manifest['map_id']} != {map_id}")
    if verify:
        _verify_files(directory, manifest)
    files = manifest['files']
    addresses = (_load_yaml(directory / ADDRESSES_NAME, {}) or {}).get('addresses', [])
    gates = (_load_yaml(directory / GATES_NAME, {}) or {}).get('gates', [])
    fast = (_load_yaml(directory / ZONES_NAME, {}) or {}).get('fast', [])
    return MapBundle(
        map_id=map_id, floor=str(manifest['floor']), directory=str(directory),
        bundle_sha=manifest['bundle_sha'], map_yaml=str(directory / MAP_YAML_NAME),
        keepout_yaml=str(directory / 'keepout.yaml') if 'keepout.yaml' in files else '',
        speed_yaml=str(directory / 'speed.yaml') if 'speed.yaml' in files else '',
        addresses=[Address(
            address_id=item['id'], name=item['name'], room=str(item.get('room', '')),
            x_m=item['x'], y_m=item['y'], yaw_rad=item['yaw'], map_id=item['map_id'],
            floor=str(item['floor'])) for item in addresses],
        gates=[Gate(
            gate_id=item['id'], name=item['name'], polygon=item['polygon'],
            end_a=(item['a']['x'], item['a']['y'], item['a']['yaw']),
            end_b=(item['b']['x'], item['b']['y'], item['b']['yaw']),
            width_m=item.get('width_m', 0.0), room_side=item.get('room_side', 'b'),
            reach_m=item.get('reach_m', DEFAULT_GATE_REACH_M),
            lateral_m=item.get('lateral_m', DEFAULT_GATE_LATERAL_M)) for item in gates],
        fast_zones=[FastZone(zone_id=item['id'], name=item['name'], polygon=item['polygon'],
                             properties=item.get('properties', {})) for item in fast])


def find_address(addresses: List[Address], query: str) -> Optional[Address]:
    """Adresi kimlik, genel kimlik ya da oda numarasiyla bulur.

    Args:
        addresses: Adres tablosu.
        query: Aranan metin.

    Returns:
        Eslesen adres; yoksa None.
    """
    for address in addresses:
        if query in (address.address_id, address.global_id):
            return address
    for address in addresses:
        if address.room and address.room == query:
            return address
    return None
