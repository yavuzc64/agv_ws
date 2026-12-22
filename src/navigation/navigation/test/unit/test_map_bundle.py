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

"""map_bundle yayinlama ve yukleme mantigini denetler (ROS gerekmez)."""

import math
from pathlib import Path

from navigation.core.map_bundle import (
    _blocked_point, _corridor_warnings, _Grid, BundleError, find_address, load_building,
    load_building_config, load_bundle, load_catalog, merge_masks, publish_bundle, read_pgm,
    write_pgm, yaw_from_pose)
import pytest
import yaml

WIDTH, HEIGHT = 4, 3
FREE = 255


def _pose(x: float, y: float, yaw: float) -> dict:
    """Editorun PoseStamped.pose duzeninde poz uretir."""
    return {'position': {'x': x, 'y': y, 'z': 0.0},
            'orientation': {'x': 0.0, 'y': 0.0, 'z': math.sin(yaw / 2), 'w': math.cos(yaw / 2)}}


def _waypoint(waypoint_id: str, kind: str, pose: dict, properties=None) -> dict:
    """Editor nokta kaydi uretir."""
    return {'id': waypoint_id, 'name': waypoint_id.upper(), 'type': kind, 'pose': pose,
            'properties': properties or {}}


def _layer(layer_id: str, role, zones=None) -> dict:
    """Editor katmani uretir; rol editorun purpose etiketiyle yazilir."""
    purposes = {'speed': 'speed_limit', 'fast': 'safe'}
    properties = {'purpose': purposes.get(role, role)} if role else {}
    return {'id': layer_id, 'name': layer_id, 'mask_value': 100, 'properties': properties,
            'zones': zones or []}


def _zone(zone_id: str, properties=None) -> dict:
    """Editor bolgesi uretir."""
    return {'id': zone_id, 'name': zone_id, 'properties': properties or {},
            'polygon': [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]}


def make_editor_map(root: Path, layers: list, waypoints: list, masks: dict) -> Path:
    """Gecici klasorde editor harita klasoru (raw + r0001, etkin r0001) kurar."""
    map_dir = root / 'editor_map'
    revision = map_dir / 'revisions' / 'r0001'
    (revision / 'masks').mkdir(parents=True)
    write_pgm(revision / 'map.pgm', WIDTH, HEIGHT, bytes([FREE]) * (WIDTH * HEIGHT))
    (revision / 'map.yaml').write_text(yaml.safe_dump({
        'image': 'map.pgm', 'mode': 'trinary', 'resolution': 0.05, 'origin': [0.0, 0.0, 0.0],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}))
    (revision / 'zones.yaml').write_text(yaml.safe_dump({'version': 1, 'layers': layers}))
    (revision / 'waypoints.yaml').write_text(
        yaml.safe_dump({'version': 1, 'frame_id': 'map', 'waypoints': waypoints}))
    for layer_id, pixels in masks.items():
        write_pgm(revision / 'masks' / f'{layer_id}.pgm', WIDTH, HEIGHT, pixels)
        (revision / 'masks' / f'{layer_id}.yaml').write_text(yaml.safe_dump({
            'image': f'{layer_id}.pgm', 'mode': 'scale', 'resolution': 0.05,
            'origin': [0.0, 0.0, 0.0], 'negate': 0, 'occupied_thresh': 1.0, 'free_thresh': 0.0}))
    (map_dir / 'active.yaml').write_text(yaml.safe_dump({'revision': 'r0001'}))
    return map_dir


def _mask(cell: int, value: int) -> bytes:
    """Tek hucresi dolu (value piksel) maske pikselleri."""
    pixels = bytearray([FREE]) * (WIDTH * HEIGHT)
    pixels[cell] = value
    return bytes(pixels)


def test_merge_masks_takes_largest_mask_value() -> None:
    """Birlesimde piksel bazinda en kucuk deger (en buyuk maske degeri) kalir."""
    first = (2, 1, bytes([255, 100]))
    second = (2, 1, bytes([50, 200]))
    assert merge_masks([first, second]) == (2, 1, bytes([50, 100]))


def test_merge_masks_rejects_size_mismatch() -> None:
    """Boyutlari farkli maskeler birlestirilemez."""
    with pytest.raises(BundleError):
        merge_masks([(2, 1, bytes(2)), (1, 1, bytes(1))])


def test_yaw_from_pose_round_trip() -> None:
    """Kuaterniyondan cikan yon, uretilen yonle ayni olur."""
    assert yaw_from_pose(_pose(0, 0, 1.2)) == pytest.approx(1.2)
    assert yaw_from_pose(_pose(0, 0, -2.5)) == pytest.approx(-2.5)


def test_publish_and_load_full_bundle(tmp_path: Path) -> None:
    """Maske, adres, hizli bolge ve gecit yayinlanir ve ayni degerlerle yuklenir."""
    waypoints = [
        _waypoint('oda_204', 'goal', _pose(1.0, 2.0, 0.5), {'room': '204'}),
        _waypoint('kapi_a', 'via', _pose(0.0, 0.0, 0.0), {'gate': 'kapi', 'end': 'a'}),
        _waypoint('kapi_b', 'via', _pose(1.0, 0.0, 0.0), {'gate': 'kapi', 'end': 'B'}),
        _waypoint('serbest_via', 'via', _pose(5.0, 5.0, 0.0)),
    ]
    layers = [
        _layer('yasak', 'keepout', [_zone('z1')]), _layer('keepout2', 'keepout', [_zone('z2')]),
        _layer('yavas', 'speed', [_zone('z3')]),
        _layer('hizli', 'fast', [_zone('koridor', {'v': 1.0})]),
        _layer('gecitler', 'gate', [_zone('kapi', {'width_m': 0.9})]),
        _layer('notlar', None),
    ]
    masks = {'yasak': _mask(0, 0), 'keepout2': _mask(1, 0), 'yavas': _mask(2, 100),
             'hizli': _mask(3, 0), 'gecitler': _mask(4, 0), 'notlar': _mask(5, 0)}
    editor = make_editor_map(tmp_path, layers, waypoints, masks)
    result = publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    assert result.warnings == ["katman 'notlar' purpose etiketi yok, yayinlanmadi"]

    bundle = load_bundle(str(tmp_path / 'nav'), 'kat0')
    assert bundle.floor == '0' and bundle.bundle_sha == result.bundle_sha
    assert bundle.map_key == f'kat0@{result.bundle_sha[:12]}'
    _, _, keepout = read_pgm(Path(bundle.keepout_yaml).with_suffix('.pgm'))
    assert keepout[0] == 0 and keepout[1] == 0 and keepout[2] == FREE
    assert yaml.safe_load(Path(bundle.keepout_yaml).read_text())['image'] == 'keepout.pgm'
    assert bundle.speed_yaml.endswith('speed.yaml')
    assert [address.global_id for address in bundle.addresses] == ['kat0/oda_204']
    assert bundle.addresses[0].room == '204'
    assert bundle.addresses[0].yaw_rad == pytest.approx(0.5)
    assert [zone.zone_id for zone in bundle.fast_zones] == ['koridor']
    gate = bundle.gates[0]
    assert gate.gate_id == 'kapi' and gate.width_m == 0.9
    assert gate.end_a[:2] == (0.0, 0.0) and gate.end_b[:2] == (1.0, 0.0)


def test_bundle_without_mask_roles_gets_empty_masks(tmp_path: Path) -> None:
    """Maske katmani yoksa harita boyutunda bos maskeler yazilir (filtreler hep acik)."""
    editor = make_editor_map(tmp_path, [], [], {})
    publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    bundle = load_bundle(str(tmp_path / 'nav'), 'kat0')
    width, height, _ = read_pgm(Path(bundle.directory) / 'map.pgm')
    for path in (bundle.keepout_yaml, bundle.speed_yaml):
        assert read_pgm(Path(path).with_suffix('.pgm'))[2] == b'\xff' * width * height
    assert bundle.addresses == [] and bundle.gates == []


def test_republish_replaces_bundle_and_changes_sha(tmp_path: Path) -> None:
    """Yeniden yayin eski paketin yerine gecer; icerik degisince ozet degisir."""
    editor = make_editor_map(tmp_path, [], [], {})
    first = publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    waypoints = [_waypoint('oda_1', 'goal', _pose(0.0, 0.0, 0.0))]
    (editor / 'revisions' / 'r0001' / 'waypoints.yaml').write_text(
        yaml.safe_dump({'version': 1, 'frame_id': 'map', 'waypoints': waypoints}))
    second = publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    assert first.bundle_sha != second.bundle_sha
    addresses = load_bundle(str(tmp_path / 'nav'), 'kat0').addresses
    assert [a.address_id for a in addresses] == ['oda_1']
    assert sorted(path.name for path in (tmp_path / 'nav').iterdir()) == [
        'building.yaml', 'kat0']


@pytest.mark.parametrize('waypoints', [
    [_waypoint('a', 'via', _pose(0, 0, 0), {'gate': 'kapi', 'end': 'a'})],
    [_waypoint('a', 'via', _pose(0, 0, 0), {'gate': 'kapi', 'end': 'a'}),
     _waypoint('b', 'via', _pose(0, 0, 0), {'gate': 'kapi', 'end': 'a'})],
    [_waypoint('a', 'via', _pose(0, 0, 0), {'gate': 'baska', 'end': 'a'})],
    [_waypoint('a', 'via', _pose(0, 0, 0), {'gate': 'kapi', 'end': 'x'})],
])
def test_gate_end_errors_raise(tmp_path: Path, waypoints: list) -> None:
    """Eksik, tekrarlanan, bilinmeyen gecite bagli ya da hatali uclar yayini durdurur."""
    layers = [_layer('gecitler', 'gate', [_zone('kapi')])]
    editor = make_editor_map(tmp_path, layers, waypoints, {})
    with pytest.raises(BundleError):
        publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    assert not (tmp_path / 'nav' / 'kat0').exists()


def test_unknown_role_raises(tmp_path: Path) -> None:
    """Taninmayan rol yayini durdurur."""
    editor = make_editor_map(tmp_path, [_layer('x', 'bilinmeyen')], [], {'x': _mask(0, 0)})
    with pytest.raises(BundleError):
        publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')


def test_missing_mask_file_raises(tmp_path: Path) -> None:
    """Rolu olan katmanin maske dosyasi yoksa yayin durur."""
    editor = make_editor_map(tmp_path, [_layer('x', 'keepout')], [], {})
    with pytest.raises(BundleError):
        publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')


def test_missing_active_revision_raises(tmp_path: Path) -> None:
    """Revizyon verilmez ve etkin revizyon yoksa hata verilir; raw acikca secilebilir."""
    editor = make_editor_map(tmp_path, [], [], {})
    (editor / 'active.yaml').unlink()
    with pytest.raises(BundleError):
        publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    with pytest.raises(BundleError):
        publish_bundle(editor, 'kat0', '0', tmp_path / 'nav', revision='raw')


def test_load_detects_modified_file(tmp_path: Path) -> None:
    """Yayindan sonra elle degistirilen dosya yuklemede reddedilir."""
    editor = make_editor_map(tmp_path, [], [], {})
    publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    path = tmp_path / 'nav' / 'kat0' / 'addresses.yaml'
    path.write_text(path.read_text() + '# degisti\n')
    with pytest.raises(BundleError):
        load_bundle(str(tmp_path / 'nav'), 'kat0')
    assert load_bundle(str(tmp_path / 'nav'), 'kat0', verify=False).map_id == 'kat0'


def test_load_missing_bundle_raises(tmp_path: Path) -> None:
    """Olmayan paket anlasilir bir hatayla reddedilir."""
    with pytest.raises(BundleError):
        load_bundle(str(tmp_path), 'yok')


def test_find_address_by_id_global_id_and_room(tmp_path: Path) -> None:
    """Adres kimlik, genel kimlik ve oda numarasiyla bulunur."""
    waypoints = [_waypoint('oda_204', 'goal', _pose(1, 2, 0), {'room': '204'}),
                 _waypoint('sarj', 'goal', _pose(3, 4, 0))]
    editor = make_editor_map(tmp_path, [], waypoints, {})
    publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    addresses = load_bundle(str(tmp_path / 'nav'), 'kat0').addresses
    assert find_address(addresses, 'sarj').address_id == 'sarj'
    assert find_address(addresses, 'kat0/oda_204').address_id == 'oda_204'
    assert find_address(addresses, '204').address_id == 'oda_204'
    assert find_address(addresses, '999') is None


def test_gate_room_properties_are_published_and_validated(tmp_path: Path) -> None:
    """Gecit oda ozellikleri yayinlanir; gecersiz oda tarafi reddedilir."""
    waypoints = [_waypoint('a', 'via', _pose(0, 0, 0), {'gate': 'kapi', 'end': 'a'}),
                 _waypoint('b', 'via', _pose(1, 0, 0), {'gate': 'kapi', 'end': 'b'})]
    properties = {'room_side': 'A', 'reach_m': 2.5, 'lateral_m': 1.5}
    editor = make_editor_map(
        tmp_path, [_layer('g', 'gate', [_zone('kapi', properties)])], waypoints, {})
    publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    gate = load_bundle(str(tmp_path / 'nav'), 'kat0').gates[0]
    assert (gate.room_side, gate.reach_m, gate.lateral_m) == ('a', 2.5, 1.5)
    bad = make_editor_map(
        tmp_path / 'bad', [_layer('g', 'gate', [_zone('kapi', {'room_side': 'x'})])],
        waypoints, {})
    with pytest.raises(BundleError):
        publish_bundle(bad, 'kat0', '0', tmp_path / 'nav2')


def test_gate_defaults_when_room_properties_missing(tmp_path: Path) -> None:
    """Ozellik verilmezse oda tarafi b, bolge 3 m x 2 m yarim genislik olur."""
    waypoints = [_waypoint('a', 'via', _pose(0, 0, 0), {'gate': 'kapi', 'end': 'a'}),
                 _waypoint('b', 'via', _pose(1, 0, 0), {'gate': 'kapi', 'end': 'b'})]
    editor = make_editor_map(tmp_path, [_layer('g', 'gate', [_zone('kapi')])], waypoints, {})
    publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    gate = load_bundle(str(tmp_path / 'nav'), 'kat0').gates[0]
    assert (gate.room_side, gate.reach_m, gate.lateral_m) == ('b', 3.0, 2.0)


def test_editor_presets_are_published_by_purpose(tmp_path: Path) -> None:
    """Editor sablonlarinin yazdigi purpose degerleri ek bir etiket olmadan yayinlanir."""
    layers = [
        {'id': 'girilmez', 'name': 'g', 'mask_value': 100, 'zones': [_zone('z1')],
         'properties': {'purpose': 'keepout'}},
        {'id': 'yavas', 'name': 'y', 'mask_value': 50, 'zones': [_zone('z2')],
         'properties': {'purpose': 'speed_limit', 'speed_percent': 50}},
        {'id': 'guvenli', 'name': 's', 'mask_value': 100, 'zones': [_zone('z3')],
         'properties': {'purpose': 'safe'}},
    ]
    masks = {'girilmez': _mask(0, 0), 'yavas': _mask(1, 127), 'guvenli': _mask(2, 0)}
    editor = make_editor_map(tmp_path, layers, [], masks)
    result = publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    bundle = load_bundle(str(tmp_path / 'nav'), 'kat0')
    assert result.warnings == []
    assert bundle.keepout_yaml and bundle.speed_yaml
    assert [zone.zone_id for zone in bundle.fast_zones] == ['z3']


def test_old_role_property_alone_is_not_published(tmp_path: Path) -> None:
    """Yalniz eski role ozelligi tasiyan katman yayinlanmaz ve uyari verilir."""
    layers = [{'id': 'eski', 'name': 'e', 'mask_value': 100, 'zones': [],
               'properties': {'role': 'keepout'}}]
    editor = make_editor_map(tmp_path, layers, [], {})
    result = publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    assert len(result.warnings) == 1
    bundle = load_bundle(str(tmp_path / 'nav'), 'kat0')
    assert set(read_pgm(Path(bundle.keepout_yaml).with_suffix('.pgm'))[2]) == {255}


def _elevator_points(room: bool = True, **overrides) -> list:
    """Gecerli bir asansorun editor noktalari; overrides ile rol -> nokta listesi degisir."""
    def point(name, role, x, y, yaw, **extra):
        return _waypoint(name, 'via', _pose(x, y, yaw), dict(elevator='a1', role=role, **extra))

    points = {
        'front': [point('f', 'front', 1.0, 4.0, math.pi / 2)],
        'cabin': [point('c', 'cabin', 1.0, 5.2, 0.0)],
    }
    if room:
        points.update({
            'door_out': [point('do', 'door_out', 3.0, 0.0, math.pi / 2)],
            'door_in': [point('di', 'door_in', 3.0, 1.5, 0.0)],
            'route': [point('r2', 'route', 1.0, 3.0, 0.0, order=2),
                      point('r1', 'route', 3.0, 3.0, 0.0, order=1)]})
    points.update(overrides)
    return [waypoint for role in points.values() for waypoint in role]


def test_elevator_is_published_and_loaded(tmp_path: Path) -> None:
    """Asansor noktalari elevators.yaml'a yazilir; route properties.order sirasina dizilir."""
    editor = make_editor_map(tmp_path, [], _elevator_points(), {})
    publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    elevator = load_bundle(str(tmp_path / 'nav'), 'kat0').elevators[0]
    assert elevator.elevator_id == 'a1'
    assert elevator.door_out[:2] == (3.0, 0.0) and elevator.door_in[:2] == (3.0, 1.5)
    assert [pose[:2] for pose in elevator.route] == [(3.0, 3.0), (1.0, 3.0)]
    assert elevator.front[:2] == (1.0, 4.0) and elevator.cabin[:2] == (1.0, 5.2)


def test_elevator_without_room_needs_only_front_and_cabin(tmp_path: Path) -> None:
    """Odasi olmayan katta yalniz front ve cabin yeterlidir."""
    editor = make_editor_map(tmp_path, [], _elevator_points(room=False), {})
    publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    elevator = load_bundle(str(tmp_path / 'nav'), 'kat0').elevators[0]
    assert elevator.door_out is None and elevator.door_in is None and elevator.route == []


def test_bundle_without_elevators_loads_empty(tmp_path: Path) -> None:
    """Asansoru olmayan (ya da eski) paket bos asansor listesiyle yuklenir."""
    editor = make_editor_map(tmp_path, [], [], {})
    publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    assert not (tmp_path / 'nav' / 'kat0' / 'elevators.yaml').exists()
    assert load_bundle(str(tmp_path / 'nav'), 'kat0').elevators == []


def _drop(role: str) -> dict:
    """Bir rolu noktalardan cikarmak icin override."""
    return {role: []}


def _move(role: str, x: float, y: float) -> dict:
    """Bir rolun noktasini tasimak icin override (route disindaki roller)."""
    base = {waypoint['id']: waypoint for waypoint in _elevator_points()}
    ids = {'door_in': 'di', 'cabin': 'c', 'front': 'f', 'door_out': 'do'}
    waypoint = dict(base[ids[role]])
    waypoint['pose'] = _pose(x, y, 0.0 if role in ('door_in', 'cabin') else math.pi / 2)
    return {role: [waypoint]}


@pytest.mark.parametrize('overrides', [
    _drop('front'), _drop('cabin'), _drop('door_in'), _drop('door_out'),
    _move('door_in', 3.2, 1.5),    # kapi eksenine 0.2 m uzak
    _move('door_in', 3.0, -1.0),   # eksenin gerisinde
    _move('cabin', 1.2, 5.2),      # asansor eksenine 0.2 m uzak
])
def test_elevator_errors_raise(tmp_path: Path, overrides: dict) -> None:
    """Eksik rol, eksenden sapma ve eksenin gerisindeki nokta yayini durdurur."""
    editor = make_editor_map(tmp_path, [], _elevator_points(**overrides), {})
    with pytest.raises(BundleError):
        publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    assert not (tmp_path / 'nav' / 'kat0').exists()


def test_elevator_property_errors_raise(tmp_path: Path) -> None:
    """Bilinmeyen rol, goal turu, tekrar eden ve eksik route sirasi yayini durdurur."""
    cases = {
        'rol': [_waypoint('x', 'via', _pose(0, 0, 0), {'elevator': 'a1', 'role': 'baska'})],
        'tur': [_waypoint('x', 'goal', _pose(0, 0, 0), {'elevator': 'a1', 'role': 'front'})],
        'sira': [_waypoint('x', 'via', _pose(0, 0, 0), {'elevator': 'a1', 'role': 'route'})],
        'tekrar': _elevator_points() + [
            _waypoint('r3', 'via', _pose(2, 3, 0),
                      {'elevator': 'a1', 'role': 'route', 'order': 1})],
        'cift_front': _elevator_points() + [
            _waypoint('f2', 'via', _pose(1, 4, 0), {'elevator': 'a1', 'role': 'front'})],
    }
    for name, waypoints in cases.items():
        editor = make_editor_map(tmp_path / name, [], waypoints, {})
        with pytest.raises(BundleError):
            publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')


def test_elevator_corridor_warning(tmp_path: Path) -> None:
    """Hat boyunca 0.35 m icinde dolu hucre varsa yalniz uyari verilir."""
    pixels = bytearray([FREE]) * (WIDTH * HEIGHT)
    pixels[5] = 0
    grid = _Grid(WIDTH, HEIGHT, bytes(pixels), 0.05, (0.0, 0.0), 0, 0.65)
    assert _blocked_point(grid, (0.0, 0.1, 0.0), (0.2, 0.1, 0.0), 0.35) is not None
    free = _Grid(WIDTH, HEIGHT, bytes([FREE]) * (WIDTH * HEIGHT), 0.05, (0.0, 0.0), 0, 0.65)
    assert _blocked_point(free, (0.0, 0.1, 0.0), (0.2, 0.1, 0.0), 0.35) is None
    assert _corridor_warnings('a1', [(0.0, 0.1, 0.0), (0.2, 0.1, 0.0)], grid)


def _through_points(front_b_y: float = 6.4) -> list:
    """Kabini A (alt) ve B (ust) kapili, on odasiz asansor noktalari."""
    def point(name, role, y, yaw, **extra):
        return _waypoint(name, 'via', _pose(1.0, y, yaw), dict(elevator='a2', role=role, **extra))

    up = math.pi / 2
    return [point('fa', 'front', 4.0, up), point('c', 'cabin', 5.2, up),
            point('fb', 'front', front_b_y, -up, door='b')]


def test_elevator_with_two_doors(tmp_path: Path) -> None:
    """Iki kapili asansorde her kapi kendi front noktasini tasir, kabin tektir."""
    editor = make_editor_map(tmp_path, [], _through_points(), {})
    result = publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    elevator = load_bundle(str(tmp_path / 'nav'), 'kat0').elevators[0]
    assert sorted(elevator.landings) == ['a', 'b'] and elevator.primary_door == 'a'
    assert elevator.landings['b'].front[:2] == (1.0, 6.4)
    assert not any('iceri bakmali' in warning for warning in result.warnings)


def test_elevator_with_only_door_b(tmp_path: Path) -> None:
    """Bu katta yalniz B kapisi aciliyorsa birincil kapi b'dir."""
    points = [point for point in _through_points() if point['id'] != 'fa']
    editor = make_editor_map(tmp_path, [], points, {})
    publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    elevator = load_bundle(str(tmp_path / 'nav'), 'kat0').elevators[0]
    assert elevator.primary_door == 'b' and elevator.front[:2] == (1.0, 6.4)


def test_unknown_door_raises(tmp_path: Path) -> None:
    """Kapi yalniz a ya da b olabilir."""
    points = _through_points()
    points[0]['properties']['door'] = 'c'
    editor = make_editor_map(tmp_path, [], points, {})
    with pytest.raises(BundleError):
        publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')


def test_old_elevator_record_loads_as_door_a(tmp_path: Path) -> None:
    """Tek kapili eski elevators.yaml kaydi kapi a olarak okunur."""
    editor = make_editor_map(tmp_path, [], _elevator_points(), {})
    publish_bundle(editor, 'kat0', '0', tmp_path / 'nav')
    path = tmp_path / 'nav' / 'kat0' / 'elevators.yaml'
    record = yaml.safe_load(path.read_text())['elevators'][0]
    old = {'id': 'a1', 'name': 'a1', 'cabin': record['cabin'], **record['landings']['a']}
    path.write_text(yaml.safe_dump({'elevators': [old]}))
    elevator = load_bundle(str(tmp_path / 'nav'), 'kat0', verify=False).elevators[0]
    assert list(elevator.landings) == ['a'] and elevator.door_out[:2] == (3.0, 0.0)


def test_building_keeps_one_package_per_floor(tmp_path: Path) -> None:
    """Yayin katin etkin paketini degistirir; paket baska kata tasinirsa eski kaydi silinir."""
    editor = make_editor_map(tmp_path, [], [], {})
    root = tmp_path / 'nav'
    publish_bundle(editor, 'kat0', '0', root)
    publish_bundle(editor, 'kat1', '1', root)
    publish_bundle(editor, 'yeni', '0', root)
    assert load_building(root) == {'0': 'yeni', '1': 'kat1'}
    publish_bundle(editor, 'yeni', '2', root)
    assert load_building(root) == {'1': 'kat1', '2': 'yeni'}


def test_publish_keeps_hand_written_settings(tmp_path: Path) -> None:
    """Yayin elle yazilan ayarlari korur; olmayan terminal adi uyari verir."""
    editor = make_editor_map(tmp_path, [], [_waypoint('sarj', 'goal', _pose(0, 0, 0))], {})
    root = tmp_path / 'nav'
    root.mkdir()
    (root / 'building.yaml').write_text(yaml.safe_dump({
        'home_floor': '0', 'floors': {'0': {'map_id': 'eski', 'terminals': ['sarj', 'yok']}},
        'elevators': {'a': {'priority': 2}}}))
    result = publish_bundle(editor, 'kat0', '0', root)
    assert any("terminal 'yok'" in warning for warning in result.warnings)
    assert not any("terminal 'sarj'" in warning for warning in result.warnings)
    config = load_building_config(root)
    assert config['home_floor'] == '0' and config['elevators'] == {'a': {'priority': 2}}
    assert config['floors']['0'] == {'map_id': 'kat0', 'terminals': ['sarj', 'yok']}


def test_elevator_is_compared_across_floors(tmp_path: Path) -> None:
    """Katlar arasi kapi geometrisi ve katalog eksigi uyari verir."""
    root = tmp_path / 'nav'
    root.mkdir()
    (root / 'building.yaml').write_text(
        yaml.safe_dump({'elevators': {'a2': {'priority': 3}}}))
    first = publish_bundle(make_editor_map(tmp_path / 'e0', [], _through_points(), {}),
                           'kat0', '0', root)
    assert any('baska hicbir katta' in warning for warning in first.warnings)
    assert not any('building.yaml icinde yok' in warning for warning in first.warnings)
    same = publish_bundle(make_editor_map(tmp_path / 'e1', [], _through_points(), {}),
                          'kat1', '1', root)
    assert not any('fark' in warning or 'baska hicbir' in warning for warning in same.warnings)
    shifted = publish_bundle(
        make_editor_map(tmp_path / 'e2', [], _through_points(front_b_y=6.8), {}),
        'kat2', '2', root)
    assert any('kapi b' in warning and 'fark 0.40 m' in warning for warning in shifted.warnings)
    assert load_catalog(root) == {'a2': {'priority': 3}}


@pytest.mark.parametrize('text, expected', [
    ('floors: [\n', 'okunamadi'),
    ("floors: {'0': {terminals: Sarj}}\n", 'liste olmali'),
    ('elevators: {a: {priority: yuksek}}\n', 'tam sayi'),
    ('elevators: {a: {enabled: 1}}\n', 'true ya da false'),
])
def test_broken_building_file_is_explained_and_not_overwritten(
        tmp_path: Path, text: str, expected: str) -> None:
    """Yanlis yazilan ayar dosyasi nedeniyle reddedilir; yayin dosyanin ustune yazmaz."""
    root = tmp_path / 'nav'
    root.mkdir()
    (root / 'building.yaml').write_text(text)
    with pytest.raises(BundleError, match=expected):
        load_building_config(root)
    with pytest.raises(BundleError, match=expected):
        publish_bundle(make_editor_map(tmp_path, [], [], {}), 'kat0', '0', root)
    assert (root / 'building.yaml').read_text() == text
    assert not (root / 'kat0').exists()
