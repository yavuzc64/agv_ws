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

"""Coklu teslimat: siralama, onay, terminal."""

from agv_manager.core.mission import (
    Action, choose_terminal, Mission, order_stops, Phase)
from navigation.core.map_bundle import Address


def _address(address_id: str, floor: str, x: float = 0.0, terminal: bool = False) -> Address:
    """Test adresi."""
    return Address(address_id=address_id, name=address_id, room='', x_m=x, y_m=0.0, yaw_rad=0.0,
                   map_id=f'kat{floor}', floor=floor, terminal=terminal)


def test_stops_are_grouped_by_floor_then_nearest() -> None:
    """Once bulunulan kat, sonra en yakin kat; kat icinde en yakin once, tekrar bir kez."""
    stops = [_address('ust', '3', 1.0), _address('uzak', '0', 9.0), _address('orta', '2'),
             _address('yakin', '0', 1.0), _address('yakin', '0', 1.0)]
    ordered = order_stops(stops, '0', (0.0, 0.0))
    assert [stop.address_id for stop in ordered] == ['yakin', 'uzak', 'orta', 'ust']
    entries = order_stops([_address('a', '2', 0.0), _address('b', '2', 8.0)], '0',
                          floor_entries={'2': (9.0, 0.0)})
    assert [stop.address_id for stop in entries] == ['b', 'a']


def test_terminal_prefers_this_floor_then_home() -> None:
    """Bu katta en yakin terminal, yoksa ana kat, o da yoksa en yakin kat."""
    addresses = [_address('t0', '0', 5.0, True), _address('t1', '0', 1.0, True),
                 _address('ev', '3', 0.0, True), _address('oda', '2')]
    assert choose_terminal(addresses, '0', (0.0, 0.0), '3').address_id == 't1'
    assert choose_terminal(addresses, '2', None, '3').address_id == 'ev'
    assert choose_terminal(addresses, '2', None, '9').floor == '3'
    assert choose_terminal([_address('oda', '0')], '0', None, '0') is None


def _actions(commands: list) -> list:
    """Komut eylemleri."""
    return [command.action for command in commands]


def test_mission_confirms_each_stop_then_returns() -> None:
    """Her durakta onay beklenir; son onaydan sonra terminale gidilir."""
    mission = Mission()
    assert mission.start(['k/a', 'k/b'])[0].target == 'k/a'
    assert mission.start(['k/c']) == [] and mission.confirm() == []
    assert mission.arrived() == [] and mission.phase is Phase.WAITING_CONFIRM
    assert mission.confirm()[0].target == 'k/b'
    mission.arrived()
    assert _actions(mission.confirm()) == [Action.DRIVE_TERMINAL]
    mission.arrived()
    assert not mission.is_active


def test_mission_failure_goes_straight_to_terminal_then_help() -> None:
    """Duraga ulasilamazsa onaysiz donulur; donus de basarisizsa yardim."""
    mission = Mission()
    mission.start(['k/a', 'k/b'])
    assert _actions(mission.failed('yol yok')) == [Action.DRIVE_TERMINAL]
    assert _actions(mission.failed('kapali')) == [Action.HELP] and not mission.is_active


def test_mission_cancel_and_manual_return() -> None:
    """Iptal surusu keser; elle terminale donus gorev yokken de calisir."""
    mission = Mission()
    assert mission.cancel() == []
    mission.start(['k/a'])
    assert _actions(mission.cancel()) == [Action.CANCEL_DRIVE]
    assert _actions(mission.go_terminal()) == [Action.DRIVE_TERMINAL]
    mission.start(['k/a'])
    assert mission.phase is Phase.RETURNING
