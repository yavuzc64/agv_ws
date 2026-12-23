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

"""Asansor gorevinin manager tarafi: servis, Nav2'den yurutucuye devir ve geri donus.

ManagerNode'u buyutmemek icin ayri tutulur (DetourClient gibi dugumu referans alir). Sira ve
kesinti kurallari ROS'suz core/elevator_task.py'dedir. Bu sinif komutlari uygular:

Nav2'den yurutucuye devir (her asamadan once): 1. robot durur (teker hizi esik altinda,
elevator_settle_s boyunca), 2. monitor RECOVERY profiline alinir ve monitorun bildirdigi profil
beklenir, 3. PLC pivot modu istenir (FieldInputs.force_pivot) ve onayi beklenir, 4. ElevatorRide
hedefi gonderilir. Asama bitince profil NAV'a, PLC normale doner ve yerel costmap temizlenir.
Profili ve PLC alan modunu yalniz manager yazar (K27); yurutucu yazmaz.
Gorev basariyla biterse robot durunca konum kontrolu istenir (kabinde degil, haritali alanda).
"""

import math
import time
from typing import Optional
import uuid

from agv_manager.core.elevator_network import find_routes, nearest_door
from agv_manager.core.elevator_route import (
    STAGE_ENTER_CABIN, stage_route, STAGE_TO_FRONT)
from agv_manager.core.elevator_task import (
    Action, build_program, ElevatorTask, Event, Phase, WAIT_DOOR_OPEN, WAIT_RESUME)
from agv_manager.core.elevator_zone import exit_stages, locate, Zone
from agv_manager.core.nav_task_fsm import Event as NavEvent
from agv_manager.core.system_fsm import Mode
from agv_nav_msgs.action import ElevatorRide
from agv_nav_msgs.msg import MonitorState
from agv_nav_msgs.srv import ElevatorCommand, SetMonitorProfile
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from std_msgs.msg import Header
from std_srvs.srv import Empty
from unique_identifier_msgs.msg import UUID

SETTLING = 'SETTLING'
PROFILE = 'PROFILE'
PLC = 'PLC'
SENDING = 'SENDING'
ACCEPT = 'ACCEPT'
RUNNING = 'RUNNING'
INTERRUPTING_MODES = (Mode.BOOT, Mode.MANUAL, Mode.HELP, Mode.FAULT)
SETTLE_TIMEOUT_S = 15.0
SERVER_LOST_S = 3.0
ACCEPT_WAIT_S = 3.0   # [s] hedef kabul cevabi bundan gec gelirse kaybolmus sayilir
PROFILE_RETRY_S = 1.0
MONITOR_FRESH_S = 1.0
PLC_PIVOT_STATE = 'pivot'
TRIP_WAIT_S = 60.0   # TAHMIN: bir asansor gorevi bitince robotun IDLE olmasi icin azami sure


def _pose_message(pose: tuple) -> Pose:
    """(x, y, yaw) uclusunden geometry_msgs/Pose uretir.

    Args:
        pose: (x, y, yaw) [m, m, rad].

    Returns:
        Poz.
    """
    message = Pose()
    message.position.x, message.position.y = pose[0], pose[1]
    message.orientation.z = math.sin(pose[2] / 2.0)
    message.orientation.w = math.cos(pose[2] / 2.0)
    return message


class ElevatorClient:
    """Asansor gorevi: ~/elevator servisi, Nav2 segmenti ve ElevatorRide asamalari."""

    def __init__(self, node) -> None:
        """Servisi ve action istemcisini kurar.

        Args:
            node: ManagerNode (parametreler, istemciler ve durum buradan okunur).
        """
        self.node = node
        self.task = ElevatorTask()
        self.client = ActionClient(node, ElevatorRide, node._value('elevator_action'))
        node.create_service(ElevatorCommand, '~/elevator', self.on_command)
        self.force_pivot = False
        self._goal_uuid: Optional[UUID] = None
        self.step_name = ''
        self.segment = 0
        self.clearance_m = float('nan')
        self._stage: Optional[tuple] = None
        self._phase = ''
        self._phase_since_s = 0.0
        self._still_since_s: Optional[float] = None
        self._last_profile_s = float('-inf')
        self._server_lost_since_s: Optional[float] = None
        self._send_future = None
        self._goal_handle = None
        self._result_future = None
        self._is_handed_in = False
        self._sleep_due_s: Optional[float] = None
        self.entry_door = ''
        self.exit_door = ''
        self.target_floor = ''
        self.problem_elevators: set = set()
        self._pending: Optional[tuple] = None   # ('map' | 'loc', baslangic [s])
        self.trip = None                        # kat disi hedef adresi (map_bundle.Address)
        self._trip_since_s = 0.0
        self._wait_since_s: Optional[float] = None
        self.is_switching = False               # odadan cikip diger asansore gecis suruyor
        self.is_door_timed_out = False          # kapi suresi doldu, operator karari bekleniyor

    @property
    def _on_demand_group(self) -> str:
        """Istege bagli yurutucu grubunun adi; grup surekli aciksa ya da yoksa bos."""
        node = self.node
        name = node._value('elevator_group')
        if name in node.group_rules and node._value(f'{name}.on_demand'):
            return name
        return ''

    def _wake_executor(self) -> None:
        """Istege bagli yurutucuyu acar ve bekleyen kapatmayi iptal eder."""
        self._sleep_due_s = None
        if self._on_demand_group:
            self.node.supervisor.wake(self._on_demand_group)

    def _sleep_executor_when_due(self, now_s: float) -> None:
        """Gorev bittikten elevator_linger_s sonra istege bagli yurutucuyu kapatir.

        Args:
            now_s: Tekduze saat [s].
        """
        if self._sleep_due_s is not None and now_s >= self._sleep_due_s:
            self._sleep_due_s = None
            self.node.supervisor.sleep(self._on_demand_group)

    # ---------------------------------------------------------------- servis

    def on_command(self, request: ElevatorCommand.Request,
                   response: ElevatorCommand.Response) -> ElevatorCommand.Response:
        """Asansor komutunu isler; uygun degilse nedenini soyler.

        Args:
            request: Komut, asansor kimligi ve hedef kat.
            response: Doldurulacak cevap.

        Returns:
            Cevap.
        """
        handlers = {'start': self._on_start, 'confirm': self._on_confirm,
                    'cancel': self._on_cancel, 'exit': self._on_exit,
                    'retry': self._on_retry, 'switch': self._on_switch,
                    'floor_arrival': self.node.on_floor_arrival}
        handler = handlers.get(request.command)
        if handler is None:
            response.message = f'bilinmeyen komut: {request.command}'
            return response
        response.message = handler(request)
        response.accepted = not response.message.startswith('reddedildi')
        return response

    def _on_start(self, request: ElevatorCommand.Request) -> str:
        """Gorevi baslatir.

        Args:
            request: Istek.

        Returns:
            Cevap metni; 'reddedildi' ile baslarsa komut kabul edilmemistir.
        """
        node = self.node
        refusal = self._start_refusal(request)
        if refusal:
            return f'reddedildi: {refusal}'
        plan = self._plan_ride(request)
        if isinstance(plan, str):
            return f'reddedildi: {plan}'
        elevator, entry_door, exit_door, target_floor = plan
        self.entry_door, self.exit_door, self.target_floor = entry_door, exit_door, target_floor
        exit_elevator = node.building.elevator(target_floor, elevator.elevator_id)
        has_room = elevator.landings[entry_door].door_out is not None
        exit_has_room = exit_elevator.landings[exit_door].door_out is not None
        self._wake_executor()
        self._run(self.task.start_program(elevator.elevator_id, build_program(
            has_room, exit_has_room, target_floor != node.bundle.floor)))
        if not self.task.is_active:
            return f'reddedildi: {node.operator.last_reason or self.task.message}'
        door_text = f' ({entry_door} kapisindan biner, {exit_door} kapisindan cikar)'
        return f'asansor gorevi baslatildi: {elevator.elevator_id}, kat {target_floor}{door_text}'

    def _plan_ride(self, request: ElevatorCommand.Request):
        """Asansoru, binis ve cikis kapisini ve hedef kati secer.

        Args:
            request: Istek (elevator_id, bos olmayan target_floor baska kat demektir).

        Returns:
            (asansor, binis kapisi, cikis kapisi, hedef kat); olmuyorsa neden metni.
        """
        node = self.node
        bundle = node.bundle
        pose = node._amcl_pose()
        position = None if pose is None else (pose[0], pose[1])
        target = request.target_floor or bundle.floor
        elevator = self._elevator(request.elevator_id)
        if target == bundle.floor:
            door = nearest_door(elevator, position)
            return elevator, door, door, target
        if node.building is None or target not in node.building.floors:
            return f'hedef kat yok: {target}'
        routes = [rides for rides in find_routes(node.building, bundle.floor, target, position,
                                                 excluded=self.problem_elevators)
                  if len(rides) == 1 and rides[0].elevator_id == elevator.elevator_id]
        if not routes:
            return (f"'{elevator.elevator_id}' asansoru {bundle.floor} -> {target} "
                    'dogrudan gitmiyor')
        ride = routes[0][0]
        return elevator, ride.entry_door, ride.exit_door, target

    def _start_refusal(self, request: ElevatorCommand.Request) -> str:
        """Gorevin baslayamama nedenini verir.

        Args:
            request: Istek.

        Returns:
            Neden; baslayabiliyorsa bos.
        """
        node = self.node
        bundle = node.bundle
        if self.task.is_active:
            return 'asansor gorevi zaten suruyor'
        if node.system.mode is not Mode.IDLE or node.task.is_active or node.operator.is_busy:
            return f'mod {node.system.mode.name}: yalniz IDLE ve gorev yokken baslar'
        if bundle is None:
            return 'harita paketi yuklu degil'
        if self._elevator(request.elevator_id) is None:
            ids = ', '.join(item.elevator_id for item in bundle.elevators) or 'yok'
            return f"haritada '{request.elevator_id}' asansoru yok (var olanlar: {ids})"
        if not self._on_demand_group and not self.client.server_is_ready():
            return f'{node._value("elevator_action")} sunucusu hazir degil'
        return ''

    def _on_confirm(self, _: ElevatorCommand.Request) -> str:
        """Bekleyen onayi verir.

        Args:
            _: Istek (kullanilmaz).

        Returns:
            Cevap metni.
        """
        node = self.node
        if not self.task.waiting_for:
            return 'reddedildi: onay beklenmiyor'
        if node.system.mode in INTERRUPTING_MODES or node.motor.is_lost:
            return (f'reddedildi: mod {node.system.mode.name}; '
                    'once kol birakilmali ya da onaylanmali')
        self.is_door_timed_out = False
        self._wait_since_s = None
        self._dispatch(Event.CONFIRM)
        return 'onay verildi'

    def _on_retry(self, request: ElevatorCommand.Request) -> str:
        """Kapi beklemesini ayni asansorde bastan baslatir (sure sayaci sifirlanir).

        Kabine giris asamasi durmussa (kapi kapali) asama kaldigi yerden yeniden denenir.

        Args:
            request: Istek.

        Returns:
            Cevap metni.
        """
        if not self.task.is_active or not self.task.is_door_decision:
            return 'reddedildi: kapi onayi beklenmiyor'
        if self.task.waiting_for == WAIT_RESUME:
            message = self._on_confirm(request)
            if message.startswith('reddedildi'):
                return message
            return 'kabine giris yeniden deneniyor'
        self.is_door_timed_out = False
        self._wait_since_s = None
        self.problem_elevators.discard(self.task.elevator_id)
        self.task.message = f'{self.task.elevator_id}: kapi beklemesi yeniden basladi'
        self.node.operator.decide('task', f'asansor: {self.task.message}')
        return 'kapi beklemesi yeniden basladi'

    def _on_switch(self, _: ElevatorCommand.Request) -> str:
        """Bu asansoru sorunlu isaretler ve ayni hedef icin siradaki asansore gecer.

        Yalniz kapi karari beklerken (robot asansor onunde: kapi onayi ya da durmus kabine giris)
        kabul edilir. Baska yol yoksa hicbir sey degismez ve bekleme surer.

        Args:
            _: Istek (kullanilmaz).

        Returns:
            Cevap metni; 'reddedildi' ile baslarsa gecis yapilmamistir.
        """
        node = self.node
        task = self.task
        if not task.is_active or not task.is_door_decision:
            return 'reddedildi: kapi onayi beklenmiyor'
        bad_id = task.elevator_id
        destination = self.trip
        target = self.target_floor
        pose = node._amcl_pose()
        if destination is not None:
            point, floor = (destination.x_m, destination.y_m), destination.floor
        else:
            point, floor = None, target
        routes = [rides for rides in find_routes(
            node.building, node.bundle.floor, floor,
            None if pose is None else (pose[0], pose[1]), point,
            excluded=self.problem_elevators | {bad_id}) if rides]
        if not routes:
            return f'reddedildi: {bad_id} disinda {floor}. kata giden asansor yok'
        ride = routes[0][0]
        elevator = self._elevator(bad_id)
        where = None if pose is None or elevator is None else locate(elevator, pose[:2])
        self.problem_elevators.add(bad_id)
        self.is_door_timed_out = False
        self.cancel()
        if where is not None and where.zone is not Zone.OUTSIDE:
            # Robot asansor odasinda: once kapidan cikar, sonra _step_trip diger asansoru baslatir.
            stages = exit_stages(elevator, where)
            self.trip, self._trip_since_s = destination, time.monotonic()
            self.is_switching = True
            self._wake_executor()
            self._run(self.task.start_exit(bad_id, stages))
            node.operator.decide('task', f'asansor degisiyor: {bad_id} odasindan cikis basladi')
            return (f'{bad_id} sorunlu isaretlendi; once odadan cikilacak, sonra '
                    f'{ride.elevator_id} ile devam edilecek')
        message = self._on_start(ElevatorCommand.Request(
            command='start', elevator_id=ride.elevator_id, target_floor=ride.to_floor))
        if message.startswith('reddedildi'):
            self.trip = None
            return f'{bad_id} birakildi ama {ride.elevator_id} baslamadi: {message}'
        self.trip, self._trip_since_s = destination, time.monotonic()
        node.operator.decide('task', f'asansor degisti: {bad_id} -> {ride.elevator_id}')
        return f'{bad_id} sorunlu isaretlendi; {ride.elevator_id} ile devam: {message}'

    def _on_exit(self, request: ElevatorCommand.Request) -> str:
        """Kesilen gorevden sonra robotu bulundugu asansor bolgesinden cikarir.

        Robotun AMCL pozu kabin, kapi hatti ya da oda rotasi uzerindeyse mevcut cikis asamalari
        kalinan yerden calistirilir; asansor kimligi bos ise bulundugu asansor aranir.

        Args:
            request: Istek (elevator_id bos olabilir).

        Returns:
            Cevap metni; 'reddedildi' ile baslarsa cikis baslamamistir.
        """
        node = self.node
        refusal = self._exit_refusal()
        if refusal:
            return f'reddedildi: {refusal}'
        pose = node._amcl_pose()
        elevators = [self._elevator(request.elevator_id)] if request.elevator_id \
            else list(node.bundle.elevators)
        for elevator in elevators:
            if elevator is None:
                continue
            where = locate(elevator, pose[:2])
            if where.zone is Zone.OUTSIDE:
                continue
            if where.door != elevator.primary_door:
                return (f'reddedildi: robot {where.door} kapisinda; ikinci kapidan cikis '
                        'henuz yok')
            stages = exit_stages(elevator, where)
            self._wake_executor()
            self._run(self.task.start_exit(elevator.elevator_id, stages))
            return (f'asansor bolgesinden cikis basladi: {elevator.elevator_id} '
                    f'({where.zone.value})')
        return 'reddedildi: robot bir asansor bolgesinde gorunmuyor'

    def _exit_refusal(self) -> str:
        """Cikisin baslayamama nedenini verir; baslayabiliyorsa bos."""
        node = self.node
        if self.task.is_active:
            return 'asansor gorevi zaten suruyor'
        if node.system.mode is not Mode.IDLE or node.task.is_active or node.operator.is_busy:
            return f'mod {node.system.mode.name}: yalniz IDLE ve gorev yokken baslar'
        if node.bundle is None or node._amcl_pose() is None:
            return 'harita paketi ya da konum yok'
        if not self._on_demand_group and not self.client.server_is_ready():
            return f'{node._value("elevator_action")} sunucusu hazir degil'
        return ''

    def _on_cancel(self, _: ElevatorCommand.Request) -> str:
        """Gorevi iptal eder.

        Args:
            _: Istek (kullanilmaz).

        Returns:
            Cevap metni.
        """
        if not self.task.is_active:
            return 'reddedildi: suren asansor gorevi yok'
        self.cancel()
        return 'asansor gorevi iptal edildi'

    def cancel(self) -> None:
        """Suren asansor gorevini iptal eder (~/cancel ve panel iptali bunu cagirir)."""
        self._dispatch(Event.CANCEL)

    # ---------------------------------------------------------------- komutlari uygulama

    def _elevator(self, elevator_id: str):
        """Haritadaki asansoru kimlikle bulur.

        Args:
            elevator_id: Asansor kimligi.

        Returns:
            Elevator; yoksa None.
        """
        bundle = self.node.bundle
        if bundle is None:
            return None
        return next((item for item in bundle.elevators if item.elevator_id == elevator_id), None)

    def _dispatch(self, event: Event, reason: str = '', segment: int = 0) -> None:
        """Olayi sirali makineye verir, degisen mesaji karar gunlugune yazar ve komutlari uygular.

        Args:
            event: Olay.
            reason: STAGE_FAILED nedeni.
            segment: STAGE_FAILED devam segmenti.
        """
        before = self.task.message
        commands = self.task.handle(event, reason, segment)
        self._log_message(before)
        self._run(commands)

    def _log_message(self, before: str) -> None:
        """Gorev mesaji degistiyse gunluge ve log'a yazar.

        Args:
            before: Onceki mesaj.
        """
        if self.task.message != before:
            text = f'asansor: {self.task.message} ({self.task.step_name})'
            self.node.get_logger().info(text)
            self.node.operator.decide('task', text)

    def _run(self, commands: list) -> None:
        """Sirali makinenin komutlarini uygular.

        Args:
            commands: Command listesi.
        """
        for command in commands:
            if command.action is Action.SEND_NAV:
                self._send_nav(command.nav_target)
            elif command.action is Action.CANCEL_NAV:
                if self.node.task.is_active:
                    self.node.dispatch(NavEvent.CANCEL)
            elif command.action is Action.SEND_STAGE:
                self._begin_stage(command.stage, command.start_segment)
            elif command.action is Action.CANCEL_STAGE:
                self._cancel_stage()
            elif command.action is Action.SWITCH_MAP:
                self._begin_map_switch()
            elif command.action is Action.LOC_CHECK:
                self._pending = ('reloc', time.monotonic())
            else:
                self._finish(command.success)

    def _send_nav(self, target: str) -> None:
        """Nav2 segmentini baslatir: oda kapisinin disina ya da asansor onune normal surus.

        Args:
            target: door_out ya da front.
        """
        node = self.node
        elevator = self._elevator(self.task.elevator_id)
        landing = None if elevator is None else elevator.landings.get(self.entry_door)
        pose = getattr(landing, target) if landing is not None else None
        if pose is None:
            self._dispatch(Event.NAV_FAILED)
            return
        goal = PoseStamped(header=Header(frame_id='map'))
        goal.header.stamp = node.get_clock().now().to_msg()
        goal.pose = _pose_message(pose)
        accepted = node.start_goal(goal, node._value('controller_id'),
                                   node._value('elevator_nav_goal_checker_id'), from_elevator=True)
        if not accepted:
            self._dispatch(Event.NAV_FAILED)

    def _begin_stage(self, stage: int, start_segment: int) -> None:
        """Yurutucu asamasi icin devri baslatir (once robotun durmasi beklenir).

        Args:
            stage: ElevatorRide asamasi.
            start_segment: Baslanacak segment.
        """
        self._stage = (stage, start_segment)
        self.segment = start_segment
        self.step_name = ''
        self.clearance_m = float('nan')
        self._set_phase(SETTLING)
        self._still_since_s = None

    def _set_phase(self, phase: str) -> None:
        """Devir evresini degistirir.

        Args:
            phase: Yeni evre.
        """
        self._phase = phase
        self._phase_since_s = time.monotonic()

    def _cancel_stage(self) -> None:
        """Calisan ya da baslamak uzere olan asamayi iptal eder.

        Sonuc (canceled) gelince ya da henuz gonderilmediyse hemen STAGE_FAILED olayi uretilir;
        operator iptalinde gorev zaten bitmistir ve olay yok sayilir.
        """
        segment = self.segment
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            return
        if self._send_future is not None:
            self._send_future.add_done_callback(self._cancel_orphan)
            self._send_future = None
        self._release_stage()
        self._dispatch(Event.STAGE_FAILED, 'canceled', segment)

    @staticmethod
    def _cancel_orphan(future) -> None:
        """Iptal sonrasi kabul edilen hedefi hemen iptal eder.

        Args:
            future: Hedef kabul cevabi.
        """
        handle = future.result()
        if handle.accepted:
            handle.cancel_goal_async()

    # ---------------------------------------------------------------- periyodik adim

    def step(self, now_s: float) -> None:
        """Ana dongude cagrilir: Nav2 segmentini, kesintiyi ve devir evrelerini ilerletir.

        Args:
            now_s: Tekduze saat [s].
        """
        if not self.task.is_active:
            self._sleep_executor_when_due(now_s)
            self._step_trip(now_s)
            return
        if self.task.is_nav_running:
            self._watch_nav()
            return
        self._watch_door_wait(now_s)
        if self._pending is not None:
            self._step_pending(now_s)
            return
        node = self.node
        if (self.task.phase is Phase.RUNNING and self.task.is_stage_running
                and node.system.mode in INTERRUPTING_MODES):
            node.get_logger().warning(f'asansor asamasi kesildi: mod {node.system.mode.name}')
            self._dispatch(Event.INTERRUPTED)
        if self._stage is None:
            return
        evolve = {SETTLING: self._step_settling, PROFILE: self._step_profile,
                  PLC: self._step_plc, SENDING: self._step_sending, ACCEPT: self._step_accept,
                  RUNNING: self._step_running}
        evolve[self._phase](now_s)

    def start_trip(self, address) -> str:
        """Baska kattaki bir adrese gider: once asansorle kat degisir, sonra Nav2 ile adrese gider.

        Aktarmali yolda her asansor gorevi bitince siradaki baslatilir (_step_trip).

        Args:
            address: map_bundle.Address (baska kattan).

        Returns:
            Cevap metni; 'reddedildi' ile baslarsa yolculuk baslamamistir.
        """
        node = self.node
        refusal = self._exit_refusal()
        if refusal:
            return f'reddedildi: {refusal}'
        ride = self._next_ride(address)
        if ride is None:
            return f'reddedildi: {address.floor}. kata giden asansor yolu yok'
        self.trip, self._trip_since_s = address, time.monotonic()
        message = self._on_start(ElevatorCommand.Request(
            command='start', elevator_id=ride.elevator_id, target_floor=ride.to_floor))
        if message.startswith('reddedildi'):
            self.trip = None
            return message
        node.operator.decide('task', f'kat disi hedef: {address.global_id}')
        return f'{address.floor}. kata gidiliyor; {message}'

    def _next_ride(self, address):
        """Bulunulan kattan adresin katina giden yolun ilk binisini verir; yoksa None."""
        node = self.node
        pose = node._amcl_pose()
        routes = [rides for rides in find_routes(
            node.building, node.bundle.floor, address.floor,
            None if pose is None else (pose[0], pose[1]), (address.x_m, address.y_m),
            excluded=self.problem_elevators) if rides]
        return routes[0][0] if routes else None

    def _step_trip(self, now_s: float) -> None:
        """Asansor gorevi bitince yolculugu surdurur: sonraki binis ya da hedefe Nav2 surusu.

        Args:
            now_s: Tekduze saat [s].
        """
        node = self.node
        address = self.trip
        if address is None:
            return
        if self.task.last_success is not True:
            self.trip, self.is_switching = None, False
            return
        if node.system.mode is not Mode.IDLE or node.task.is_active or node.map_switch.is_busy:
            if time.monotonic() - self._trip_since_s > TRIP_WAIT_S:
                node.get_logger().error('kat disi hedef: robot IDLE olmadi, yolculuk birakildi')
                self.trip, self.is_switching = None, False
            return
        self.trip, self.is_switching = None, False
        if node.bundle.floor == address.floor:
            accepted = node.start_goal(
                node._address_pose(address), node._value('controller_id'),
                node._value('goal_checker_id'))
            node.get_logger().info(f'kat disi hedefe son surus: {address.global_id} '
                                   f'({"basladi" if accepted else "reddedildi"})')
            return
        ride = self._next_ride(address)
        message = ('yol yok' if ride is None else self._on_start(ElevatorCommand.Request(
            command='start', elevator_id=ride.elevator_id, target_floor=ride.to_floor)))
        if ride is None or message.startswith('reddedildi'):
            node.get_logger().error(f'kat disi hedef: sonraki binis baslamadi ({message})')
            node.operator.decide('task', f'kat disi hedef yarida kaldi: {message}')
            return
        self.trip, self._trip_since_s = address, time.monotonic()

    def _watch_door_wait(self, now_s: float) -> None:
        """Kapi onayi beklerken sure dolarsa operatorden karar ister; kendiliginden birakmaz.

        Sure building.yaml'daki door_wait_timeout_s. Dolunca gorev beklemede kalir; operator
        'Tekrar dene' (ayni asansor) ya da 'Diger asansore gec' der. Kapi acildiysa onay verir.

        Args:
            now_s: Tekduze saat [s].
        """
        node = self.node
        if self.task.waiting_for != WAIT_DOOR_OPEN or node.building is None:
            self._wait_since_s = None
            self.is_door_timed_out = False
            return
        if self._wait_since_s is None:
            self._wait_since_s = now_s
        limit_s = node.building.settings(self.task.elevator_id).door_wait_timeout_s
        if self.is_door_timed_out or now_s - self._wait_since_s <= limit_s:
            return
        self.is_door_timed_out = True
        node.get_logger().warning(
            f'{self.task.elevator_id}: kapi {limit_s:.0f} s icinde acilmadi; '
            'operator karari bekleniyor')
        self.task.message = (f'{self.task.elevator_id} kapisi {limit_s:.0f} s acilmadi: '
                             "'Tekrar dene' ya da 'Diger asansore gec' deyin")
        node.operator.decide('task', f'asansor: {self.task.message}')

    def _begin_map_switch(self) -> None:
        """Kabindeki robot icin hedef katin haritasina gecer; bitisi _step_pending bekler."""
        node = self.node
        pose = node._amcl_pose()
        error = node.switch_floor(self.task.elevator_id, self.target_floor, pose)
        if error:
            node.get_logger().error(f'kat degisimi basarisiz: {error}')
            self.task.message = f'harita degistirilemedi: {error}'
            self._dispatch(Event.MAP_FAILED, error)
            return
        self._pending = ('map', time.monotonic())

    def _step_pending(self, now_s: float) -> None:
        """Harita degisiminin ya da konum dogrulamasinin bitisini bekler ve goreve bildirir.

        Args:
            now_s: Tekduze saat [s].
        """
        node = self.node
        kind, since_s = self._pending
        waited_s = time.monotonic() - since_s
        if kind == 'map':
            # Ilk poz verilip navigasyon yeniden saglikli olunca (mod FAULT'tan cikinca) gecilir.
            is_done = (not node.map_switch.is_busy and node.arrival_pose is None
                       and node.bundle is not None and node.bundle.floor == self.target_floor
                       and node.system.mode not in INTERRUPTING_MODES)
            if is_done:
                self._pending = None
                self._dispatch(Event.MAP_OK)
            elif waited_s > node._value('elevator_map_wait_s'):
                self._pending = None
                self._dispatch(Event.MAP_FAILED, 'zaman asimi')
            return
        if waited_s < node._value('elevator_loc_settle_s'):
            return
        if kind == 'reloc':
            if not self._relocalize() and waited_s <= node._value('elevator_map_wait_s'):
                return
            # AMCL durgunken pozu yenilemez; guncelleme istenir ve ardindan olculur.
            if node.nomotion_client.service_is_ready():
                node.nomotion_client.call_async(Empty.Request())
            self._pending = ('loc', time.monotonic())
            return
        measurement = node.measure_match()
        if measurement is None:
            if waited_s > node._value('elevator_map_wait_s'):
                self._pending = None
                self._dispatch(Event.LOC_FAILED, 'olculemedi')
            return
        self._pending = None
        ratio, is_possible = measurement
        node.get_logger().info(f'asansor konum dogrulama: uyum %{ratio * 100:.0f}')
        is_match_ok = ratio >= node._value('elevator_loc_min_match')
        reason = (f'uyum %{ratio * 100:.0f}' if is_possible
                  else f'uyum %{ratio * 100:.0f} ama poz haritada durulamaz (duvara cok yakin)')
        self._dispatch(Event.LOC_OK if is_possible and is_match_ok
                       else Event.LOC_FAILED, reason if is_match_ok else f'{reason}; uyum dusuk')

    def _relocalize(self) -> bool:
        """Inilen kapinin asansor onu cevresinde pozu yeniden verir.

        Arama sonucu zayifsa beklenen poz (asansor onu, sirt kabine) verilir; son karari
        ardindan gelen uyum olcumu verir. Kesilen odadan cikis surdurulurken robot odanin baska
        yerinde olabilir: once AMCL pozunun cevresi aranir, zayif sonucta poza dokunulmaz.

        Returns:
            Tarama ya da harita henuz yoksa False (yeniden denenir).
        """
        node = self.node
        elevator = self._elevator(self.task.elevator_id)
        if elevator is None:
            return True
        landing = elevator.landings.get(self.exit_door) or elevator.landings.get(
            elevator.primary_door)
        if landing is None:
            return True
        front, cabin = landing.front, elevator.cabin
        yaw_rad = math.atan2(front[1] - cabin[1], front[0] - cabin[0])
        centers = [(front[0], front[1], yaw_rad)]
        is_resuming = self.task.is_locating_for_resume
        pose = node._amcl_pose() if is_resuming else None
        if pose is not None:
            centers.insert(0, pose)
        return node.relocalize_near(centers, None if is_resuming else centers[0]) is not None

    @property
    def needs_scan(self) -> bool:
        """Konum yenileme ya da olcumu bekleniyor mu (manager taramaya abone olur)."""
        return self._pending is not None and self._pending[0] in ('reloc', 'loc')

    def _watch_nav(self) -> None:
        """Nav2 segmentinin bitisini izler ve sirali makineye bildirir."""
        from agv_manager.core.nav_task_fsm import TaskState
        state = self.node.task.state
        if state is TaskState.DONE:
            self._dispatch(Event.NAV_OK)
        elif state in (TaskState.FAILED, TaskState.NONE):
            self._dispatch(Event.NAV_FAILED)

    def _is_still(self) -> bool:
        """Soyler: robot duruyor ve Nav2 gorevi ya da operator eylemi yok mu.

        Returns:
            Duruyorsa True.
        """
        node = self.node
        linear, angular = node.wheel_twist
        return (abs(linear) <= node._value('elevator_still_linear_mps')
                and abs(angular) <= node._value('elevator_still_angular_rad_s')
                and not node.task.is_active and not node.operator.is_busy)

    def _step_settling(self, now_s: float) -> None:
        """Robotun elevator_settle_s boyunca durmasini bekler.

        Args:
            now_s: Tekduze saat [s].
        """
        if not self._is_still():
            self._still_since_s = None
        elif self._still_since_s is None:
            self._still_since_s = now_s
        elif now_s - self._still_since_s >= self.node._value('elevator_settle_s'):
            self._set_phase(PROFILE)
            return
        if time.monotonic() - self._phase_since_s > SETTLE_TIMEOUT_S:
            self._fail_stage('timeout: robot durmadi')

    def _step_profile(self, now_s: float) -> None:
        """Monitorun RECOVERY profilini bildirmesini bekler.

        Args:
            now_s: Tekduze saat [s].
        """
        node = self.node
        self._is_handed_in = True
        message = node.monitor_message
        is_fresh = now_s - node.monitor_seen_s < MONITOR_FRESH_S
        if message is not None and is_fresh and message.profile == MonitorState.PROFILE_RECOVERY:
            self.force_pivot = True
            self._set_phase(PLC)
            return
        if now_s - self._last_profile_s >= PROFILE_RETRY_S:
            self._last_profile_s = now_s
            node.set_profile(SetMonitorProfile.Request.PROFILE_RECOVERY)
        if time.monotonic() - self._phase_since_s > node._value('elevator_profile_wait_s'):
            self._fail_stage('monitor RECOVERY profiline gecmedi')

    def _step_plc(self, now_s: float) -> None:
        """PLC pivot modunun onayini bekler; gelmezse uyarip yine de devam eder.

        Kullanici karari (2026-12-02): PLC calismasa da olur; en kisitlayici mod korunur.

        Args:
            now_s: Tekduze saat [s].
        """
        node = self.node
        waited_s = time.monotonic() - self._phase_since_s
        if node.plc_field_state == PLC_PIVOT_STATE:
            self._set_phase(SENDING)
        elif waited_s > node._value('elevator_plc_wait_s'):
            node.get_logger().warning(
                f'PLC pivot modu onaylanmadi (durum {node.plc_field_state!r}); asama PLC pivotsuz '
                'baslatiliyor')
            self._set_phase(SENDING)

    def _step_sending(self, now_s: float) -> None:
        """Asama hedefini (ElevatorRide) kurar ve gonderir.

        Args:
            now_s: Tekduze saat [s].
        """
        if not self.client.server_is_ready():
            wait_s = (self.node._value('elevator_start_wait_s') if self._on_demand_group
                      else SERVER_LOST_S)
            if time.monotonic() - self._phase_since_s > wait_s:
                self._fail_stage('asansor yurutucusu hazir degil')
            return
        goal = self._build_goal()
        if goal is None:
            self._fail_stage('asansor noktalari bulunamadi')
            return
        self._goal_uuid = UUID(uuid=list(uuid.uuid4().bytes))
        self._send_future = self.client.send_goal_async(
            goal, feedback_callback=self._on_feedback, goal_uuid=self._goal_uuid)
        self._set_phase(ACCEPT)

    def _build_goal(self) -> Optional[ElevatorRide.Goal]:
        """Asamanin ElevatorRide hedefini harita noktalarindan kurar.

        Returns:
            Hedef; asansor ya da gerekli noktalar yoksa None.
        """
        stage, start_segment = self._stage
        elevator = self._elevator(self.task.elevator_id)
        if elevator is None:
            return None
        door = self.entry_door if stage in (STAGE_TO_FRONT, STAGE_ENTER_CABIN) \
            else self.exit_door
        landing = elevator.landings.get(door)
        if landing is None:
            return None
        try:
            built = stage_route(stage, landing.front, elevator.cabin, landing.door_out,
                                landing.door_in, landing.route)
        except ValueError as error:
            self.node.get_logger().error(f'asama rotasi kurulamadi: {error}')
            return None
        heading = built.exit_heading_rad
        return ElevatorRide.Goal(
            stage=stage, elevator_id=elevator.elevator_id,
            route=[_pose_message(pose) for pose in built.poses],
            exit_heading=float('nan') if heading is None else float(heading),
            start_segment=start_segment, axis_check=built.axis_check)

    def _on_feedback(self, message) -> None:
        """Yurutucunun geri bildirimini saklar (durum mesajina yazilir).

        Args:
            message: ElevatorRide geri bildirim sarmalayicisi.
        """
        feedback = message.feedback
        self.step_name = feedback.step
        self.segment = feedback.segment
        self.clearance_m = feedback.front_clearance_m

    def _step_accept(self, now_s: float) -> None:
        """Hedefin kabul sonucunu isler.

        Args:
            now_s: Tekduze saat [s].
        """
        if self._send_future is None:
            return
        if not self._send_future.done():
            if time.monotonic() - self._phase_since_s > ACCEPT_WAIT_S:
                self._adopt_goal()
            return
        handle = self._send_future.result()
        self._send_future = None
        if not handle.accepted:
            self._fail_stage('yurutucu hedefi reddetti')
            return
        self._goal_handle = handle
        self._result_future = handle.get_result_async()
        self._server_lost_since_s = None
        self._set_phase(RUNNING)

    def _adopt_goal(self) -> None:
        """Kabul cevabi kaybolan hedefi kendi kimligiyle izlemeye alir.

        Yurutucu hedefi alip asamayi surdugu halde kabul cevabi ulasmayabiliyor ("failed to send
        response", saha 2026-12-21: manager sonsuza dek bekledi). Sonuc hedef kimligiyle istenir;
        yurutucu hedefi hic almadiysa basarisiz sonuc doner ve operator onayi beklenir.
        """
        self.node.get_logger().warning(
            'asansor yurutucusunun kabul cevabi gelmedi; hedef kimligiyle sonuc izleniyor')
        response = ElevatorRide.Impl.SendGoalService.Response(accepted=True)
        self._send_future = None
        self._goal_handle = ClientGoalHandle(self.client, self._goal_uuid, response)
        self._result_future = self._goal_handle.get_result_async()
        self._server_lost_since_s = None
        self._set_phase(RUNNING)

    def _step_running(self, now_s: float) -> None:
        """Calisan asamanin sonucunu bekler; yurutucu kaybolursa asamayi hatali bitirir.

        Args:
            now_s: Tekduze saat [s].
        """
        if self._result_future.done():
            result = self._result_future.result().result
            self._stage_result(Event.STAGE_OK if result.success else Event.STAGE_FAILED,
                               result.reason, int(result.segment))
            return
        if self.client.server_is_ready():
            self._server_lost_since_s = None
        elif self._server_lost_since_s is None:
            self._server_lost_since_s = now_s
        elif now_s - self._server_lost_since_s > SERVER_LOST_S:
            self._fail_stage('server_lost: yurutucu yanit vermiyor')

    # ---------------------------------------------------------------- devir sonu

    def _release_stage(self) -> None:
        """Asama tutamaclarini birakir (calisan hedef varsa iptal edilmis sayilir)."""
        self._stage = None
        self._phase = ''
        self._goal_handle = None
        self._result_future = None

    def _fail_stage(self, reason: str) -> None:
        """Asamayi, yurutucu calismadan hatali bitirir.

        Args:
            reason: Hata nedeni.
        """
        segment = self.segment
        self.node.get_logger().error(f'asansor asamasi baslatilamadi: {reason}')
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._stage_result(Event.STAGE_FAILED, reason, segment)

    def _stage_result(self, event: Event, reason: str, segment: int) -> None:
        """Asama sonucunu sirali makineye verir; sirada baska asama yoksa Nav2'ye geri doner.

        Args:
            event: STAGE_OK ya da STAGE_FAILED.
            reason: Hata nedeni.
            segment: Devam segmenti.
        """
        self._release_stage()
        before = self.task.message
        commands = self.task.handle(event, reason, segment)
        self._log_message(before)
        if not any(command.action is Action.SEND_STAGE for command in commands):
            self._hand_out()
        self._run(commands)

    def _hand_out(self) -> None:
        """Monitoru NAV profiline, PLC'yi normale alir ve yerel costmap'i temizler."""
        self.force_pivot = False
        if not self._is_handed_in:
            return
        self._is_handed_in = False
        self.node.set_profile(SetMonitorProfile.Request.PROFILE_NAV)
        self.node.clear_local_costmap()

    def _finish(self, success: bool) -> None:
        """Gorev bitince acik isleri kapatir; basarida robot durunca konum kontrolu ister.

        Args:
            success: Gorev basariyla mi bitti.
        """
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._release_stage()
        self._pending = None
        if not success:
            self.trip = None
            self.is_switching = False
        if success and not self.is_switching:
            self.problem_elevators.clear()
        self._hand_out()
        self.node.get_logger().info(
            f'asansor gorevi bitti (basari={success}): {self.task.message}')
        self.node.operator.decide('task', f'asansor: {self.task.message}')
        if self._on_demand_group:
            self._sleep_due_s = time.monotonic() + self.node._value('elevator_linger_s')
        if success:
            self.node.schedule_post_recovery_check()

    def shut_down(self) -> None:
        """Kapanirken suren asamayi iptal eder."""
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self.force_pivot = False
