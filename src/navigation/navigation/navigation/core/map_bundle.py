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
    elevators.yaml  asansor noktalari (type=via; properties.elevator, role, order)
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
ELEVATORS_NAME = 'elevators.yaml'
ELEVATOR_ROLES = ('door_out', 'door_in', 'route', 'front', 'cabin')
# door_in kapi ekseninden, cabin asansor ekseninden bu kadardan fazla sapamaz [m]; gecit
# manevrasi eksene dayanir ve K26'da kapi payi robotun her yaninda yaklasik 5 cm cikti.
ELEVATOR_AXIS_TOL_M = 0.05
# Oda ici hatlarda robotun (60x60, yari genislik 0.30) yanlarinda aranan bos koridor [m].
ELEVATOR_CORRIDOR_M = 0.35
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


Pose = Tuple[float, float, float]


@dataclass
class Elevator:
    """Bir kattaki asansor noktalari; sira door_out, door_in, route, front, cabin.

    Attributes:
        elevator_id: Butun katlarda ayni olan asansor kimligi.
        name: Gorunen ad.
        front: Asansor kapisinin onu (x, y, yaw), kapiya bakar.
        cabin: Kabin ortasi (x, y, yaw).
        door_out: Oda kapisinin disi; bu katta oda yoksa None.
        door_in: Oda kapisinin ici, kapi ekseninde; bu katta oda yoksa None.
        route: door_in'den front'a ara noktalar, sirali.
    """

    elevator_id: str
    name: str
    front: Pose
    cabin: Pose
    door_out: Optional[Pose] = None
    door_in: Optional[Pose] = None
    route: List[Pose] = field(default_factory=list)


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
        elevators: Asansor noktalari.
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
    elevators: List[Elevator] = field(default_factory=list)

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


def _collect_elevator_points(waypoints: List[dict]) -> Dict[str, Dict[str, list]]:
    """properties.elevator tasiyan noktalari asansore ve role gore toplar.

    Args:
        waypoints: Editor nokta listesi.

    Returns:
        Asansor kimligi -> rol -> (nokta, sira) listesi.

    Raises:
        BundleError: Tur via degilse, rol bilinmiyorsa ya da route sirasi eksik ya da tekrarsa.
    """
    points: Dict[str, Dict[str, list]] = {}
    for waypoint in waypoints:
        properties = waypoint.get('properties') or {}
        if 'elevator' not in properties:
            continue
        name, elevator_id = waypoint['id'], str(properties['elevator']).strip()
        role = str(properties.get('role', '')).strip().lower()
        if waypoint.get('type') != 'via':
            raise BundleError(f"nokta '{name}' asansor noktasi: turu 'Ara nokta' olmali")
        if not elevator_id:
            raise BundleError(f"nokta '{name}' icin asansor kimligi bos")
        if role not in ELEVATOR_ROLES:
            raise BundleError(f"nokta '{name}' icin properties.role {ELEVATOR_ROLES} "
                              f'icinden olmali: {role!r}')
        order = None
        if role == 'route':
            try:
                order = int(properties['order'])
            except (KeyError, TypeError, ValueError):
                raise BundleError(f"nokta '{name}' route: properties.order tam sayi olmali")
        points.setdefault(elevator_id, {}).setdefault(role, []).append((waypoint, order))
    return points


def _pose_of(waypoint: dict) -> Pose:
    """Editor noktasindan (x, y, yaw) uretir.

    Args:
        waypoint: Editor nokta kaydi.

    Returns:
        (x, y, yaw) [m, m, rad].
    """
    position = waypoint['pose']['position']
    return float(position['x']), float(position['y']), yaw_from_pose(waypoint['pose'])


def _axis_offsets(origin: Pose, point: Pose) -> Tuple[float, float]:
    """Noktanin, origin'den origin yonunde cikan eksene gore konumunu verir.

    Args:
        origin: Eksenin basi (x, y, yaw).
        point: Olculen nokta.

    Returns:
        (eksen boyunca ilerleme [m], eksene yanal uzaklik [m]); yanal mutlak degerdir.
    """
    dx, dy = point[0] - origin[0], point[1] - origin[1]
    along = math.cos(origin[2]) * dx + math.sin(origin[2]) * dy
    lateral = abs(math.cos(origin[2]) * dy - math.sin(origin[2]) * dx)
    return along, lateral


def _check_on_axis(elevator_id: str, origin: str, target: str, poses: Dict[str, Pose]) -> None:
    """Denetler: hedef nokta origin ekseninin onunde ve ELEVATOR_AXIS_TOL_M icinde mi.

    Args:
        elevator_id: Asansor kimligi (hata mesaji icin).
        origin: Eksenin rol adi (door_out ya da front).
        target: Eksende olmasi gereken rol (door_in ya da cabin).
        poses: Rol -> poz.

    Raises:
        BundleError: Nokta eksende degilse ya da eksenin gerisindeyse.
    """
    along, lateral = _axis_offsets(poses[origin], poses[target])
    if along <= 0.0:
        raise BundleError(f"asansor '{elevator_id}': {target}, {origin} yonunun onunde olmali "
                          f'(ilerleme {along:.2f} m)')
    if lateral > ELEVATOR_AXIS_TOL_M:
        raise BundleError(
            f"asansor '{elevator_id}': {target}, {origin} eksenine {lateral:.2f} m uzak "
            f'(en cok {ELEVATOR_AXIS_TOL_M} m); x ve y degerlerini eksene oturtun')


def _single_poses(elevator_id: str, roles: Dict[str, list]) -> Dict[str, Pose]:
    """Tek olmasi gereken rollerin pozlarini verir; eksik ve tekrar eden rolu reddeder.

    Args:
        elevator_id: Asansor kimligi.
        roles: Rol -> (nokta, sira) listesi.

    Returns:
        Rol -> poz (route disindakiler).

    Raises:
        BundleError: front ya da cabin yoksa, bir rol birden cok kez varsa, door_out ile
            door_in birlikte degilse ya da route door_out olmadan verilmisse.
    """
    for role in ELEVATOR_ROLES:
        if role != 'route' and len(roles.get(role, [])) > 1:
            raise BundleError(f"asansor '{elevator_id}': '{role}' birden fazla nokta")
    for role in ('front', 'cabin'):
        if role not in roles:
            raise BundleError(f"asansor '{elevator_id}': '{role}' noktasi eksik")
    if ('door_out' in roles) != ('door_in' in roles):
        raise BundleError(f"asansor '{elevator_id}': door_out ve door_in birlikte verilmeli")
    if 'route' in roles and 'door_out' not in roles:
        raise BundleError(f"asansor '{elevator_id}': route noktalari icin door_out gerekli")
    return {role: _pose_of(roles[role][0][0]) for role in ELEVATOR_ROLES
            if role != 'route' and role in roles}


def _sorted_route(elevator_id: str, entries: list) -> List[Pose]:
    """Dizer: route noktalarini properties.order sirasina gore.

    Args:
        elevator_id: Asansor kimligi.
        entries: (nokta, sira) listesi.

    Returns:
        Sirali pozlar.

    Raises:
        BundleError: Sira tekrar ediyorsa.
    """
    orders = [order for _, order in entries]
    if len(set(orders)) != len(orders):
        raise BundleError(f"asansor '{elevator_id}': route sira numaralari tekrar ediyor: "
                          f'{sorted(orders)}')
    return [_pose_of(waypoint) for waypoint, _ in sorted(entries, key=lambda item: item[1])]


def _pose_record(pose: Pose) -> dict:
    """Pozu yaml kaydina cevirir.

    Args:
        pose: (x, y, yaw).

    Returns:
        {'x', 'y', 'yaw'}.
    """
    return {'x': pose[0], 'y': pose[1], 'yaw': pose[2]}


@dataclass
class _Grid:
    """Doluluk kontrolu icin harita: satir 0 ustte, p = doluluk olasiligi.

    Attributes:
        width: Genislik [piksel].
        height: Yukseklik [piksel].
        pixels: Satir satir piksel degerleri.
        resolution_m: Piksel kenari [m].
        origin: Sol alt piksel kosesinin (x, y) konumu [m].
        negate: map.yaml negate degeri.
        occupied_thresh: Bu olasiligin ustu dolu sayilir.
    """

    width: int
    height: int
    pixels: bytes
    resolution_m: float
    origin: Tuple[float, float]
    negate: int
    occupied_thresh: float

    def is_occupied(self, x: float, y: float) -> bool:
        """Soyler: konumdaki hucre dolu mu; harita disi dolu sayilmaz.

        Args:
            x: map cercevesinde x [m].
            y: map cercevesinde y [m].

        Returns:
            Dolu ise True.
        """
        column = int(math.floor((x - self.origin[0]) / self.resolution_m))
        row = self.height - 1 - int(math.floor((y - self.origin[1]) / self.resolution_m))
        if not (0 <= column < self.width and 0 <= row < self.height):
            return False
        value = self.pixels[row * self.width + column]
        # trinary harita: negate 0 iken koyu piksel doludur, olasilik (255 - piksel) / 255.
        probability = value / 255.0 if self.negate else (255.0 - value) / 255.0
        return probability > self.occupied_thresh


def _blocked_point(grid: _Grid, start: Pose, end: Pose, radius_m: float) -> Optional[tuple]:
    """Iki nokta arasindaki hatta radius_m icinde dolu hucre arar.

    Args:
        grid: Doluluk haritasi.
        start: Hat basi.
        end: Hat sonu.
        radius_m: Hattin her iki yaninda bakilan uzaklik [m].

    Returns:
        Ilk dolu hucrenin (x, y) konumu; yoksa None.
    """
    step_m = grid.resolution_m
    length_m = math.hypot(end[0] - start[0], end[1] - start[1])
    samples = max(1, int(length_m / step_m))
    cells = int(radius_m / step_m)
    for index in range(samples + 1):
        fraction = index / samples
        center_x = start[0] + fraction * (end[0] - start[0])
        center_y = start[1] + fraction * (end[1] - start[1])
        for row in range(-cells, cells + 1):
            for column in range(-cells, cells + 1):
                x, y = center_x + column * step_m, center_y + row * step_m
                if (math.hypot(x - center_x, y - center_y) <= radius_m
                        and grid.is_occupied(x, y)):
                    return x, y
    return None


def _corridor_warnings(elevator_id: str, chain: List[Pose], grid: _Grid) -> List[str]:
    """door_in'den front'a giden hattin her parcasi icin bos koridor uyarilari uretir.

    Args:
        elevator_id: Asansor kimligi.
        chain: door_in, route noktalari ve front, sirayla.
        grid: Doluluk haritasi.

    Returns:
        Uyari metinleri; sorun yoksa bos liste.
    """
    warnings = []
    for index in range(len(chain) - 1):
        blocked = _blocked_point(grid, chain[index], chain[index + 1], ELEVATOR_CORRIDOR_M)
        if blocked is not None:
            warnings.append(
                f"asansor '{elevator_id}': {index + 1}. parcada hatta {ELEVATOR_CORRIDOR_M} m "
                f'icinde dolu hucre ({blocked[0]:.2f}, {blocked[1]:.2f}); robot sigmayabilir, '
                'route noktalarini kontrol edin')
    return warnings


def _build_elevators(waypoints: List[dict], grid: Optional[_Grid],
                     warnings: List[str]) -> List[dict]:
    """properties.elevator tasiyan noktalardan asansor kayitlari uretir ve dogrular.

    Args:
        waypoints: Editor nokta listesi.
        grid: Koridor kontrolu icin harita; None ise kontrol yapilmaz.
        warnings: Kullaniciya gosterilecek uyarilarin eklenecegi liste.

    Returns:
        Asansor sozlukleri.

    Raises:
        BundleError: Rol eksik, tekrar, eksen disi ya da sira hatali ise.
    """
    records = []
    for elevator_id, roles in sorted(_collect_elevator_points(waypoints).items()):
        poses = _single_poses(elevator_id, roles)
        _check_on_axis(elevator_id, 'front', 'cabin', poses)
        record = {'id': elevator_id, 'name': elevator_id,
                  'front': _pose_record(poses['front']), 'cabin': _pose_record(poses['cabin'])}
        if 'door_out' in poses:
            _check_on_axis(elevator_id, 'door_out', 'door_in', poses)
            route = _sorted_route(elevator_id, roles.get('route', []))
            record['door_out'] = _pose_record(poses['door_out'])
            record['door_in'] = _pose_record(poses['door_in'])
            record['route'] = [_pose_record(pose) for pose in route]
            if grid is not None:
                chain = [poses['door_in']] + route + [poses['front']]
                warnings.extend(_corridor_warnings(elevator_id, chain, grid))
        records.append(record)
    return records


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
                                    map_id, floor, warnings)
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
                        waypoints: List[dict], map_id: str, floor: str,
                        warnings: List[str]) -> Dict[str, List[str]]:
    """Harita, maske ve tablo dosyalarini paket klasorune yazar.

    Args:
        revision_dir: Editor revizyon klasoru.
        out_dir: Paket klasoru (gecici).
        layers_by_role: Role gore katmanlar.
        waypoints: Editor nokta listesi.
        map_id: Harita kimligi.
        floor: Kat.
        warnings: Kullaniciya gosterilecek uyarilarin eklenecegi liste.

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
    grid = _Grid(width, height, pixels, float(map_yaml['resolution']),
                 (float(map_yaml['origin'][0]), float(map_yaml['origin'][1])),
                 int(map_yaml.get('negate', 0)), float(map_yaml.get('occupied_thresh', 0.65)))
    elevators = _build_elevators(waypoints, grid, warnings)
    if elevators:
        _write_yaml(out_dir / ELEVATORS_NAME, {'elevators': elevators})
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
    elevators = (_load_yaml(directory / ELEVATORS_NAME, {}) or {}).get('elevators', [])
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
                             properties=item.get('properties', {})) for item in fast],
        elevators=[_elevator_from_record(item) for item in elevators])


def _elevator_from_record(item: dict) -> Elevator:
    """Yayinlanmis asansor kaydindan Elevator uretir.

    Args:
        item: elevators.yaml kaydi.

    Returns:
        Asansor.
    """
    def pose(record: dict) -> Pose:
        """Yaml pozunu (x, y, yaw) yapar."""
        return record['x'], record['y'], record['yaw']

    door_out, door_in = item.get('door_out'), item.get('door_in')
    return Elevator(
        elevator_id=item['id'], name=item['name'], front=pose(item['front']),
        cabin=pose(item['cabin']), door_out=pose(door_out) if door_out else None,
        door_in=pose(door_in) if door_in else None,
        route=[pose(point) for point in item.get('route', [])])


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
