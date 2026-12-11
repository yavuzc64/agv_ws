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

from agv_manager.core.elevator_route import stage_route
from agv_manager.core.elevator_task import Action, ElevatorTask, Event, Phase
from agv_manager.core.elevator_zone import exit_stages, locate, Zone
from agv_manager.core.nav_task_fsm import Event as NavEvent
from agv_manager.core.system_fsm import Mode
from agv_nav_msgs.action import ElevatorRide
from agv_nav_msgs.msg import MonitorState
from agv_nav_msgs.srv import ElevatorCommand, SetMonitorProfile
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.action import ActionClient
from std_msgs.msg import Header

SETTLING = 'SETTLING'
PROFILE = 'PROFILE'
PLC = 'PLC'
SENDING = 'SENDING'
ACCEPT = 'ACCEPT'
RUNNING = 'RUNNING'
INTERRUPTING_MODES = (Mode.BOOT, Mode.MANUAL, Mode.HELP, Mode.FAULT)
SETTLE_TIMEOUT_S = 15.0
SERVER_LOST_S = 3.0
PROFILE_RETRY_S = 1.0
MONITOR_FRESH_S = 1.0
PLC_PIVOT_STATE = 'pivot'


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
        elevator = self._elevator(request.elevator_id)
        self._wake_executor()
        self._run(self.task.start(elevator.elevator_id, elevator.door_out is not None))
        return f'asansor gorevi baslatildi: {elevator.elevator_id}' if self.task.is_active \
            else f'reddedildi: {node.operator.last_reason or self.task.message}'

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
        if request.target_floor and request.target_floor != bundle.floor:
            return f'kat degisimi henuz yok (bulunulan kat {bundle.floor})'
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
        self._dispatch(Event.CONFIRM)
        return 'onay verildi'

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
            else:
                self._finish(command.success)

    def _send_nav(self, target: str) -> None:
        """Nav2 segmentini baslatir: oda kapisinin disina ya da asansor onune normal surus.

        Args:
            target: door_out ya da front.
        """
        node = self.node
        elevator = self._elevator(self.task.elevator_id)
        pose = getattr(elevator, target) if elevator is not None else None
        if pose is None:
            self._dispatch(Event.NAV_FAILED)
            return
        goal = PoseStamped(header=Header(frame_id='map'))
        goal.header.stamp = node.get_clock().now().to_msg()
        goal.pose = _pose_message(pose)
        accepted = node.start_goal(goal, node._value('controller_id'),
                                   node._value('goal_checker_id'), from_elevator=True)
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
            return
        if self.task.is_nav_running:
            self._watch_nav()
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
        self._send_future = self.client.send_goal_async(goal, feedback_callback=self._on_feedback)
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
        try:
            built = stage_route(stage, elevator.front, elevator.cabin, elevator.door_out,
                                elevator.door_in, elevator.route)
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
        if self._send_future is None or not self._send_future.done():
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
