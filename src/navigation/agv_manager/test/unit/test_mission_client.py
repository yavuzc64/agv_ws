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

"""Teslimat istemcisi: sahte manager ile durak surusu, onay, terminale donus."""

from types import SimpleNamespace

from agv_manager.core.nav_task_fsm import TaskState
from agv_manager.nodes import mission_client
from agv_manager.nodes.mission_client import MissionClient
from agv_nav_msgs.msg import ManagerState
from agv_nav_msgs.srv import SetMission
from navigation.core.map_bundle import Address


def _address(address_id: str, floor: str, x: float, terminal: bool = False) -> Address:
    """Test adresi."""
    return Address(address_id=address_id, name=address_id, room='', x_m=x, y_m=0.0, yaw_rad=0.0,
                   map_id=f'kat{floor}', floor=floor, terminal=terminal)


class _Building:
    """Iki duraklik ve bir terminalli sahte bina."""

    home_floor = '0'
    items = [_address('a', '0', 1.0), _address('b', '0', 5.0),
             _address('sarj', '0', 0.0, terminal=True)]

    def addresses(self):
        """Butun adresler (gercek Building.addresses gibi metot)."""
        return self.items

    def find_address(self, query, current_floor):
        """Genel kimlik ya da kisa kimlikle adres bulur."""
        return next((item for item in self.items
                     if query in (item.global_id, item.address_id)), None)


def _node(accept: bool = True):
    """Sahte manager: MissionClient icin gereken yuzeyi taklit eder."""
    node = SimpleNamespace(
        building=_Building(), floor='0', driven=[], helped=[],
        system=SimpleNamespace(mode=SimpleNamespace(name='IDLE'),
                               request_help=lambda text: node.helped.append(text)),
        task=SimpleNamespace(is_active=False, state=TaskState.NONE),
        elevator=SimpleNamespace(task=SimpleNamespace(is_active=False, last_success=None),
                                 trip=None, cancel=lambda: None),
        operator=SimpleNamespace(decide=lambda *args: None),
        create_service=lambda *args: None,
        get_logger=lambda: SimpleNamespace(error=lambda text: None),
        _amcl_pose=lambda: None,
        dispatch=lambda event: None)

    def go_to(request, response):
        node.driven.append(request.address)
        response.accepted, response.message = accept, 'x'
        return response
    node.on_go_to_address = go_to
    return node


def _command(client, command, stops=()):
    """Servis cagrisi."""
    return client.on_command(SetMission.Request(command=command, stops=list(stops)),
                             SetMission.Response())


def _finish_drive(client, node, state=TaskState.DONE) -> None:
    """Suren surusu bitirip step'i cagirir."""
    node.task.state = state
    client._drive_since_s -= mission_client.DRIVE_GRACE_S + 1.0
    client.step(0.0)


def test_mission_drives_confirms_and_returns_to_terminal() -> None:
    """Her durak onaylanir; son onaydan sonra terminale gidilir ve gorev biter."""
    node = _node()
    client = MissionClient(node)
    assert _command(client, 'start', ['kat0/b', 'kat0/a']).accepted
    # Konum yokken sira verilen ilk duraktan baslar.
    assert node.driven == ['kat0/b']
    _finish_drive(client, node)
    assert _command(client, 'confirm').accepted and node.driven[-1] == 'kat0/a'
    _finish_drive(client, node)
    assert _command(client, 'confirm').accepted and node.driven[-1] == 'kat0/sarj'
    _finish_drive(client, node)
    assert not client.mission.is_active


def test_failed_stop_goes_straight_to_terminal() -> None:
    """Duraga ulasilamazsa kalanlar birakilir ve terminale donulur."""
    node = _node()
    client = MissionClient(node)
    _command(client, 'start', ['kat0/a', 'kat0/b'])
    _finish_drive(client, node, TaskState.FAILED)
    assert node.driven == ['kat0/a', 'kat0/sarj']


def test_rejected_terminal_drive_calls_help() -> None:
    """Terminale de surulemezse yardim istenir."""
    node = _node(accept=False)
    client = MissionClient(node)
    response = _command(client, 'start', ['kat0/a'])
    assert node.helped and not client.mission.is_active
    assert response.accepted or response.message


def test_rejects_second_start_confirm_without_wait_and_unknown_stop() -> None:
    """Gecersiz istekler reddedilir."""
    node = _node()
    client = MissionClient(node)
    assert not _command(client, 'confirm').accepted
    assert not _command(client, 'start', ['kat0/yok']).accepted
    assert _command(client, 'start', ['kat0/a']).accepted
    assert not _command(client, 'start', ['kat0/b']).accepted
    assert _command(client, 'cancel').accepted and not client.mission.is_active


def test_state_carries_phase_and_message_through_the_mission() -> None:
    """Durum mesaji evreyi ve son gecis metnini tasir; terminale donus durakla karismaz."""
    node = _node()
    client = MissionClient(node)

    def snapshot() -> ManagerState:
        state = ManagerState()
        client.fill_state(state)
        return state

    assert snapshot().mission_phase == 'idle'
    _command(client, 'start', ['kat0/a', 'kat0/b'])
    assert snapshot().mission_phase == 'driving' and snapshot().mission_stops
    _finish_drive(client, node)
    waiting = snapshot()
    assert waiting.mission_phase == 'waiting_confirm' and waiting.mission_waiting_confirm
    _command(client, 'confirm')
    _finish_drive(client, node, TaskState.FAILED)
    returning = snapshot()
    assert returning.mission_phase == 'returning' and 'ulasilamadi' in returning.mission_message
    _finish_drive(client, node)
    assert snapshot().mission_phase == 'idle'
