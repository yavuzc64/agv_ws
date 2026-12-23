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


"""Coklu teslimat gorevi: ~/mission servisi, durak surusleri, teslim onayi ve terminale donus.

Karar mantigi core/mission.py'dedir; burasi komutlari mevcut yollara baglar: ayni kat hedefi
Nav2 ile, baska kat hedefi asansor yolculugu (ElevatorClient.start_trip) ile surulur.
"""

import time

from agv_manager.core.elevator_network import floor_entry_points
from agv_manager.core.mission import Action, choose_terminal, Mission, order_stops, Phase
from agv_manager.core.nav_task_fsm import Event as NavEvent, TaskState
from agv_nav_msgs.msg import ManagerState
from agv_nav_msgs.srv import GoToAddress, SetMission

DRIVE_GRACE_S = 1.0   # surus baslayinca bitti sayilmadan once bekleme


class MissionClient:
    """Teslimat gorevinin ust katmani."""

    def __init__(self, node) -> None:
        """Servisi kurar.

        Args:
            node: ManagerNode.
        """
        self.node = node
        self.mission = Mission()
        node.create_service(SetMission, '~/mission', self.on_command)
        self._driving = False
        self._drive_since_s = 0.0
        self._drive_floor = ''
        self._is_trip = False

    def on_command(self, request: SetMission.Request,
                   response: SetMission.Response) -> SetMission.Response:
        """Gorev komutunu isler.

        Args:
            request: start, confirm, cancel ya da go_terminal.
            response: Doldurulacak cevap.

        Returns:
            Cevap.
        """
        handlers = {'start': self._on_start, 'confirm': self._on_confirm,
                    'cancel': self._on_cancel, 'go_terminal': self._on_go_terminal}
        handler = handlers.get(request.command)
        response.message = (handler(request) if handler is not None
                            else f'bilinmeyen komut: {request.command}')
        response.accepted = not response.message.startswith('reddedildi')
        return response

    def _on_start(self, request: SetMission.Request) -> str:
        """Duraklari kata gore siralayip gorevi baslatir."""
        node = self.node
        if self.mission.is_active:
            return 'reddedildi: teslimat gorevi zaten suruyor'
        if not request.stops:
            return 'reddedildi: durak listesi bos'
        if node.system.mode.name != 'IDLE' or node.task.is_active or node.elevator.task.is_active:
            return f'reddedildi: mod {node.system.mode.name}: yalniz IDLE ve gorev yokken baslar'
        stops = []
        for text in request.stops:
            address = node.building.find_address(text, node.floor) if node.building else None
            if address is None:
                return f'reddedildi: adres bulunamadi: {text}'
            stops.append(address)
        pose = node._amcl_pose()
        position = None if pose is None else (pose[0], pose[1])
        goals = {}
        for item in stops:
            goals.setdefault(item.floor, (item.x_m, item.y_m))
        entries = floor_entry_points(node.building, node.floor, position, goals)
        ordered = order_stops(stops, node.floor, position, entries)
        self._run(self.mission.start([item.global_id for item in ordered]))
        if self.mission.phase is Phase.IDLE:
            return f'reddedildi: {self.mission.message}'
        return f'teslimat basladi: {", ".join(item.global_id for item in ordered)}'

    def _on_confirm(self, _: SetMission.Request) -> str:
        """Duraktaki teslimi onaylar."""
        if self.mission.phase is not Phase.WAITING_CONFIRM:
            return 'reddedildi: teslim onayi beklenmiyor'
        self._run(self.mission.confirm())
        return f'teslim onaylandi; {self.mission.message}'

    def _on_cancel(self, _: SetMission.Request) -> str:
        """Gorevi birakir."""
        if not self.mission.is_active:
            return 'reddedildi: suren teslimat gorevi yok'
        self._run(self.mission.cancel())
        return 'teslimat gorevi iptal edildi'

    def _on_go_terminal(self, _: SetMission.Request) -> str:
        """Kalan duraklari birakip terminale gider."""
        node = self.node
        if not self.mission.is_active and (
                node.system.mode.name != 'IDLE' or node.task.is_active):
            return f'reddedildi: mod {node.system.mode.name}'
        self._run(self.mission.go_terminal())
        return f'terminale donuluyor: {self.mission.message}'

    def cancel_from_operator(self) -> None:
        """Genel iptal geldi: surus zaten iptal ediliyor, yalniz gorev birakilir."""
        self._driving = False
        self.mission.cancel()

    def _run(self, commands: list) -> None:
        """Mission komutlarini uygular."""
        for command in commands:
            if command.action is Action.DRIVE:
                self._begin_drive(command.target)
            elif command.action is Action.DRIVE_TERMINAL:
                self._drive_to_terminal()
            elif command.action is Action.CANCEL_DRIVE:
                self._cancel_drive()
            else:
                self.node.get_logger().error('teslimat: terminale gidilemedi, yardim isteniyor')
                self.node.system.request_help(self.mission.message)
        self._log()

    def _drive_to_terminal(self) -> None:
        """En uygun terminali secip surer; terminal yoksa gorev basarisiz sayilir."""
        node = self.node
        pose = node._amcl_pose()
        terminal = choose_terminal(
            node.building.addresses() if node.building else [], node.floor,
            None if pose is None else (pose[0], pose[1]),
            node.building.home_floor if node.building else '')
        if terminal is None:
            self._driving = False
            self._run(self.mission.failed('terminal tanimli degil'))
            return
        self._begin_drive(terminal.global_id)

    def _begin_drive(self, global_id: str) -> None:
        """Adrese surusu baslatir; kabul edilmezse gorev basarisiz sayilir."""
        node = self.node
        response = node.on_go_to_address(GoToAddress.Request(address=global_id),
                                         GoToAddress.Response())
        if not response.accepted:
            self._driving = False
            node.get_logger().error(f'teslimat: {global_id} baslatilamadi: {response.message}')
            self._run(self.mission.failed(response.message))
            return
        address = node.building.find_address(global_id, node.floor)
        self._drive_floor = address.floor if address is not None else node.floor
        self._is_trip = self._drive_floor != node.floor
        self._driving, self._drive_since_s = True, time.monotonic()

    def _cancel_drive(self) -> None:
        """Suren surusu (Nav2 ya da asansor yolculugu) keser."""
        node = self.node
        self._driving = False
        node.elevator.trip = None
        if node.elevator.task.is_active:
            node.elevator.cancel()
        elif node.task.is_active:
            node.dispatch(NavEvent.CANCEL)

    def step(self, now_s: float) -> None:
        """Ana dongude cagrilir: suren surusun bitisini izler.

        Args:
            now_s: Tekduze saat [s].
        """
        node = self.node
        if not self._driving or time.monotonic() - self._drive_since_s < DRIVE_GRACE_S:
            return
        if node.elevator.task.is_active or node.elevator.trip is not None or node.task.is_active:
            return
        self._driving = False
        failed = ((self._is_trip and node.elevator.task.last_success is False)
                  or node.task.state in (TaskState.FAILED, TaskState.NONE))
        if node.task.state is not TaskState.DONE:
            failed = True
        self._run(self.mission.failed('surus basarisiz') if failed else self.mission.arrived())

    def _log(self) -> None:
        """Gorev mesaji degistiyse karar gunlugune yazar."""
        self.node.operator.decide('task', f'teslimat: {self.mission.message}')

    def fill_state(self, state: ManagerState) -> None:
        """Durum mesajinin teslimat alanlarini doldurur.

        Args:
            state: Doldurulan durum mesaji.
        """
        state.mission_stops = list(self.mission.stops) if self.mission.is_active else []
        state.mission_index = self.mission.index
        state.mission_waiting_confirm = self.mission.phase is Phase.WAITING_CONFIRM
        state.mission_phase = self.mission.phase.value
        state.mission_message = self.mission.message
