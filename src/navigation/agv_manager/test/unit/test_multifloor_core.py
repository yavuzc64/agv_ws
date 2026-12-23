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

"""Cok kat cekirdekleri: bina modeli, asansor secimi, poz donusumu, program ve bolge."""

import math

from agv_manager.core import cabin_exit
from agv_manager.core.building import Building, ElevatorSettings, load
from agv_manager.core.elevator_frame import plan_arrival, to_other_floor
from agv_manager.core.elevator_network import find_routes, floor_entry_points, Ride
from agv_manager.core.elevator_route import (
    heading_to_rad, STAGE_ENTER_CABIN, STAGE_EXIT_CABIN, stage_route, STAGE_TO_DOOR,
    STAGE_TO_FRONT)
from agv_manager.core.elevator_task import (
    Action, build_program, ElevatorTask, Event, ItemKind)
from agv_manager.core.elevator_zone import exit_stages, locate, Zone
from navigation.core.map_bundle import Address, Elevator, Landing, MapBundle
import pytest
import yaml


def _elevator(elevator_id: str, x: float = 0.0, doors: str = 'a', room: bool = False) -> Elevator:
    """Kabini (x, 0), A kapisi altta (y negatif), B kapisi ustte olan asansor."""
    up = math.pi / 2
    landings = {}
    for door in doors:
        side = -1.0 if door == 'a' else 1.0
        heading = up if door == 'a' else -up
        landing = Landing(front=(x, 2.0 * side, heading))
        if room:
            landing.door_out = (x + 3.0, 5.0 * side, heading)
            landing.door_in = (x + 3.0, 3.5 * side, heading)
        landings[door] = landing
    return Elevator(elevator_id=elevator_id, name=elevator_id, cabin=(x, 0.0, up),
                    landings=landings)


def _address(address_id: str, floor: str, x: float = 0.0, y: float = 0.0,
             terminal: bool = False) -> Address:
    """Test adresi."""
    return Address(address_id=address_id, name=address_id, room='', x_m=x, y_m=y, yaw_rad=0.0,
                   map_id=f'kat{floor}', floor=floor, terminal=terminal)


def _bundle(floor: str, elevators: list, addresses: list = ()) -> MapBundle:
    """Yalniz asansor ve adres tasiyan test paketi."""
    return MapBundle(map_id=f'kat{floor}', floor=floor, directory='', bundle_sha='',
                     map_yaml='', keepout_yaml='', speed_yaml='', addresses=list(addresses),
                     gates=[], fast_zones=[], elevators=elevators)


def _building(floors: dict, **priorities) -> Building:
    """Kat -> asansor listesi ve oncelikler."""
    return Building(
        floors={floor: _bundle(floor, elevators) for floor, elevators in floors.items()},
        catalog={key: ElevatorSettings(priority=value) for key, value in priorities.items()})


def test_route_prefers_priority_then_distance() -> None:
    """Once oncelik, esitse robota ve hedefe yakin asansor; digeri yedektir."""
    both = [_elevator('near', 0.0), _elevator('far', 20.0)]
    floors = {'0': both, '2': both}
    routes = find_routes(_building(floors, near=1, far=5), '0', '2', (0.0, -3.0))
    assert [route[0].elevator_id for route in routes] == ['far', 'near']
    routes = find_routes(_building(floors), '0', '2', (0.0, -3.0), (0.0, -3.0))
    assert [route[0].elevator_id for route in routes] == ['near', 'far']
    assert routes[0] == [Ride('near', '0', '2', 'a', 'a')]


def test_route_excludes_failed_disabled_and_unserved() -> None:
    """Sorunlu ve kapali asansor ile hedef kata gitmeyen asansor secilmez."""
    building = _building({'0': [_elevator('x'), _elevator('y', 20.0)],
                          '1': [_elevator('x')], '2': [_elevator('y', 20.0)]})
    assert [route[0].elevator_id for route in find_routes(building, '0', '2')] == ['y']
    assert find_routes(building, '0', '2', excluded={'y'}) == []
    building.catalog['x'] = ElevatorSettings(enabled=False)
    assert find_routes(building, '0', '1') == []
    assert find_routes(building, '1', '1') == [[]]


def test_route_transfers_when_no_direct_elevator() -> None:
    """Dogrudan asansor yoksa aktarmali yol bulunur."""
    building = _building({'0': [_elevator('x')], '1': [_elevator('x'), _elevator('y', 9.0)],
                          '2': [_elevator('y', 9.0)]})
    route = find_routes(building, '0', '2')[0]
    assert [(ride.elevator_id, ride.from_floor, ride.to_floor) for ride in route] == [
        ('x', '0', '1'), ('y', '1', '2')]


def test_through_elevator_exits_by_the_door_of_the_floor() -> None:
    """Hedef katta hangi kapi aciliyorsa ondan inilir; iki kapi varsa hedefe yakin olan."""
    building = _building({'0': [_elevator('t', doors='a')], '1': [_elevator('t', doors='b')],
                          '2': [_elevator('t', doors='ab')]})
    assert find_routes(building, '0', '1')[0][0].exit_door == 'b'
    assert find_routes(building, '0', '2', goal_xy=(0.0, 8.0))[0][0].exit_door == 'b'
    assert find_routes(building, '0', '2', goal_xy=(0.0, -8.0))[0][0].exit_door == 'a'


def test_exit_through_opposite_door_needs_no_turn() -> None:
    """Karsi kapidan cikista donulecek yon, kabine girilen yonle aynidir."""
    elevator = _elevator('t', doors='ab')
    entering = heading_to_rad(elevator.landings['a'].front[:2], elevator.cabin[:2])
    out = stage_route(STAGE_EXIT_CABIN, elevator.landings['b'].front, elevator.cabin)
    assert out.exit_heading_rad == pytest.approx(entering)


def test_pose_moves_with_the_cabin() -> None:
    """Kabine gore konum katlar arasinda korunur."""
    pose = to_other_floor((1.0, 2.5, 1.0), (1.0, 2.0, 0.0), (5.0, 5.0, math.pi / 2))
    assert pose == pytest.approx((4.5, 5.0, 1.0 + math.pi / 2))
    assert to_other_floor(pose, (5.0, 5.0, math.pi / 2), (1.0, 2.0, 0.0)) == pytest.approx(
        (1.0, 2.5, 1.0))


def test_floor_change_program_adds_map_switch_and_check() -> None:
    """Harita onaydan sonra degisir, konum en sonda denetlenir; oda inilen kattan gelir."""
    program = build_program(True, exit_has_room=False, change_floor=True)
    steps = [item.stage if item.kind is ItemKind.STAGE else item.kind for item in program]
    assert steps == [ItemKind.NAV, STAGE_TO_FRONT, ItemKind.WAIT, STAGE_ENTER_CABIN,
                     ItemKind.WAIT, ItemKind.SWITCH_MAP, STAGE_EXIT_CABIN, ItemKind.LOC_CHECK]
    assert build_program(False, exit_has_room=True)[-1].stage == STAGE_TO_DOOR


def test_floor_change_steps_and_retry_after_failure() -> None:
    """Harita degisemezse onayla yeniden denenir; konum dogrulaninca gorev biter."""
    task = ElevatorTask()
    task.start('t', False, change_floor=True)
    for event in (Event.NAV_OK, Event.CONFIRM, Event.STAGE_OK):
        task.handle(event)
    assert [command.action for command in task.handle(Event.CONFIRM)] == [Action.SWITCH_MAP]
    assert task.handle(Event.MAP_FAILED, 'yok') == [] and task.step_name == 'RESUME_SWITCH_MAP'
    assert [command.action for command in task.handle(Event.CONFIRM)] == [Action.SWITCH_MAP]
    assert [command.action for command in task.handle(Event.MAP_OK)] == [Action.SEND_STAGE]
    assert [command.action for command in task.handle(Event.STAGE_OK)] == [Action.LOC_CHECK]
    assert task.handle(Event.LOC_OK)[0].success and not task.is_active


def test_zone_and_exit_stages() -> None:
    """Kabin, esik, oda ve disari ayrilir; cikis kalinan yerden baslar."""
    elevator = _elevator('r', doors='a', room=True)
    cabin = locate(elevator, (0.1, 0.2))
    assert cabin.zone is Zone.CABIN
    assert exit_stages(elevator, cabin) == [(STAGE_EXIT_CABIN, 0), (STAGE_TO_DOOR, 0)]
    assert locate(elevator, (0.0, -1.5)).zone is Zone.DOORWAY
    # front noktasindaki (ya da hemen onundeki) robot odadadir: kabinden cikis degil, odadan cikis.
    at_front = locate(elevator, (0.05, -1.9))
    assert at_front.zone is Zone.ROOM and exit_stages(elevator, at_front) == [(STAGE_TO_DOOR, 0)]
    room = locate(elevator, (3.0, -4.2))
    assert room.zone is Zone.ROOM and exit_stages(elevator, room) == [
        (STAGE_TO_DOOR, room.segment)]
    assert room.segment == 1
    assert locate(elevator, (3.0, -5.1)).zone is Zone.OUTSIDE
    assert exit_stages(elevator, locate(elevator, (10.0, 10.0))) == []
    plain = _elevator('t', doors='ab')
    assert exit_stages(plain, locate(plain, (0.0, 0.1)), 'b') == [(STAGE_EXIT_CABIN, 0)]
    assert locate(plain, (0.0, 1.5)).door == 'b'


def test_addresses_resolve_across_floors() -> None:
    """Adres once bulunulan katta, sonra diger katlarda aranir."""
    building = Building(floors={
        '0': _bundle('0', [], [_address('oda', '0')]),
        '2': _bundle('2', [], [_address('oda', '2'), _address('depo', '2')])})
    assert building.find_address('oda', '2').floor == '2'
    assert building.find_address('kat0/oda', '2').floor == '0'
    assert building.find_address('depo', '0').floor == '2'
    assert building.find_address('yok', '0') is None
    assert [item.floor for item in building.addresses()] == ['0', '2', '2']


def test_load_skips_broken_bundle(tmp_path) -> None:
    """Bozuk paket digerlerini engellemez; katalog okunur."""
    (tmp_path / 'building.yaml').write_text(yaml.safe_dump({
        'home_floor': -1, 'floors': {'0': {'map_id': 'yok'}},
        'elevators': {'x': {'priority': 4}}}))
    building = load(str(tmp_path))
    assert building.floors == {} and len(building.errors) == 1
    assert building.home_floor == '-1'
    assert building.settings('x').priority == 4 and building.settings('y').enabled


def test_arrival_needs_robot_in_cabin() -> None:
    """Elle kat gecisi yalniz kabindeyken ve asansorun gittigi kata yapilir."""
    building = Building(floors={
        '0': _bundle('0', [_elevator('a')]), '2': _bundle('2', [_elevator('a', 5.0)])})
    map_id, pose = plan_arrival(building, '0', 'a', '2', (0.2, 0.0, 0.0))
    assert map_id == 'kat2'
    assert pose == pytest.approx((5.2, 0.0, 0.0))
    for args in (('0', 'a', '0', (0.0, 0.0, 0.0)), ('0', 'b', '2', (0.0, 0.0, 0.0)),
                 ('0', 'a', '1', (0.0, 0.0, 0.0))):
        with pytest.raises(ValueError):
            plan_arrival(building, *args)


def test_lenient_arrival_uses_cabin_point_when_pose_drifted() -> None:
    """Gorevde kabindeki AMCL pozu uzaklasmissa kabin noktasi pozu sayilir."""
    building = Building(floors={
        '0': _bundle('0', [_elevator('a')]), '2': _bundle('2', [_elevator('a', 5.0)])})
    _, pose = plan_arrival(building, '0', 'a', '2', (3.0, 1.0, 1.0))
    assert pose[:2] == pytest.approx((5.0, 0.0))
    assert plan_arrival(building, '0', 'a', '2', None)[1][:2] == pytest.approx((5.0, 0.0))


def test_broken_building_file_does_not_crash(tmp_path) -> None:
    """Bozuk ayar dosyasi bos bina ve aciklayan hata verir."""
    (tmp_path / 'building.yaml').write_text('elevators: {a: {priority: yuksek}}\n')
    building = load(str(tmp_path))
    assert building.floors == {} and 'priority' in building.errors[0]


def test_floor_entry_point_is_elevator_exit() -> None:
    """Baska kata inilen yer asansor onudur; ayni kat ve yolsuz kat sonuca girmez."""
    floors = {'0': [_elevator('e1')], '1': [_elevator('e1')], '5': []}
    entries = floor_entry_points(_building(floors), '0', (0.0, -3.0),
                                 {'0': (1.0, 1.0), '1': (4.0, 4.0), '5': (0.0, 0.0)})
    assert entries == {'1': (0.0, -2.0)}


def test_wall_heading_is_zero_when_parallel_and_signed_when_rotated() -> None:
    """Paralel duvarlarda aci 0; duvarlar sola donukse pozitif; duvar yoksa None."""
    def walls(angle: float) -> list:
        """Robota gore angle kadar donuk, iki yanda 0.35 m'de duvar noktalari."""
        points = []
        for step in range(10):
            along = -0.2 + 0.1 * step
            for side in (0.35, -0.35):
                points.append((along * math.cos(angle) - side * math.sin(angle),
                               along * math.sin(angle) + side * math.cos(angle)))
        return points
    assert cabin_exit.wall_heading_rad(walls(0.0), 0.3, 0.8, 1.0, 5, 0.4) == pytest.approx(0.0)
    angle = cabin_exit.wall_heading_rad(walls(0.2), 0.3, 0.8, 1.0, 5, 0.4)
    assert angle == pytest.approx(0.2, abs=0.03)
    assert cabin_exit.wall_heading_rad([(0.0, 0.3)], 0.3, 0.8, 1.0, 5, 0.4) is None
