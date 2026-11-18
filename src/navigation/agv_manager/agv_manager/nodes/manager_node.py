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

"""agv_manager dugumu: surec gruplari, navigasyon gorevi, sistem modu, isik ve siren.

Karar mantigi agv_manager.core altindadir; bu dugum yalniz ROS arayuzlerini baglar.
"""

import os
import re
import time
from typing import Dict, List, Optional

from action_msgs.msg import GoalStatus
from agv_manager.core.nav_task_fsm import Action, Event, NavTaskFsm, TaskConfig, TaskState
from agv_manager.core.peripherals import PeripheralTable
from agv_manager.core.supervisor import GroupConfig, GroupHealth, Supervisor
from agv_manager.core.system_fsm import BLOCKING_MODES, Mode, SystemFsm, SystemInputs
from agv_manager.nodes.process_runner import SubprocessRunner
from agv_nav_msgs.action import Recover
from agv_nav_msgs.msg import ManagerState, MonitorState, MotionHealth
from agv_nav_msgs.srv import SetMonitorProfile
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.task import Future
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

SHARE_TOKEN = re.compile(r'\$\(share ([A-Za-z0-9_]+)\)')
TICK_PERIOD_S = 0.1
PERIPHERAL_REFRESH_S = 1.0
EMPTY = ''   # rcl bos YAML listesini reddeder; bos liste yerine [''] yazilir ve burada ayiklanir
COVARIANCE_X, COVARIANCE_Y, COVARIANCE_YAW = 0, 7, 35


def expand_command(command: List[str]) -> List[str]:
    """Komuttaki $(share paket) ve ~ ifadelerini acar.

    Args:
        command: manager.yaml'daki komut.

    Returns:
        Yollari acilmis komut.
    """
    expanded = []
    for word in command:
        word = SHARE_TOKEN.sub(lambda match: get_package_share_directory(match.group(1)), word)
        expanded.append(os.path.expanduser(word) if word.startswith('~') else
                        word.replace(':=~', ':=' + os.path.expanduser('~')))
    return expanded


class ManagerNode(Node):
    """Sistemin tek karar noktasi: gruplari denetler, gorevi yurutur, cevre birimlerini surer."""

    def __init__(self) -> None:
        """Parametreleri okur, cekirdek nesneleri ve ROS arayuzlerini kurar, gruplari baslatir."""
        super().__init__('agv_manager')
        self._declare_parameters()
        self.runner = SubprocessRunner()
        self.group_rules: Dict[str, dict] = {}
        self.supervisor = Supervisor(self._read_groups(), self.runner)
        self.task = NavTaskFsm(TaskConfig(
            blocked_timeout_s=self._value('blocked_timeout_s'),
            max_retries=self._value('max_retries'),
            retry_delay_s=self._value('retry_delay_s'),
            settle_timeout_s=self._value('settle_timeout_s'),
            max_turnarounds=self._value('max_turnarounds')))
        self.system = SystemFsm()
        self.peripherals = PeripheralTable(
            {mode.name.lower(): self._value(f'light_{mode.name.lower()}') for mode in Mode},
            {mode.name.lower(): self._value(f'buzzer_{mode.name.lower()}') for mode in Mode})
        self.goal: Optional[PoseStamped] = None
        self.controller_id = self._value('controller_id')
        self.goal_checker_id = self._value('goal_checker_id')
        self.path = None
        self.sequence = 0            # her yeni hedef ve iptalde artar; eski action sonuclari yok sayilir
        self.follow_handle = None
        self.recover_handle = None
        self.navigate_future: Optional[Future] = None
        self.topic_seen_s: Dict[str, float] = {}
        self.topic_subscriptions: Dict[str, object] = {}
        self.manager_active: Dict[str, tuple] = {}
        self.manager_clients: Dict[str, object] = {}
        self.last_lifecycle_poll_s = 0.0
        self.last_teleop_s = float('-inf')
        self.monitor_state: Optional[int] = None
        self.monitor_seen_s = float('-inf')
        self.stuck_class = 0
        self.stuck_seen_s = float('-inf')
        self.was_stuck = False
        self.is_localized = False
        self.last_peripheral = None
        self.last_peripheral_s = float('-inf')
        self._create_interfaces()
        self.supervisor.start_all(time.monotonic())
        self.create_timer(TICK_PERIOD_S, self.on_tick)
        self.get_logger().info('gruplar baslatildi: ' + ', '.join(self.supervisor.names))

    # ---------------------------------------------------------------- parametreler

    def _declare(self, name: str, default, description: str) -> None:
        """Aciklamali bir parametre tanimlar.

        Args:
            name: Parametre adi.
            default: Varsayilan deger; tipi parametrenin tipini belirler.
            description: ASCII Turkce aciklama.
        """
        self.declare_parameter(name, default, ParameterDescriptor(description=description))

    def _value(self, name: str):
        """Parametrenin degerini dondurur.

        Args:
            name: Parametre adi.

        Returns:
            Deger.
        """
        return self.get_parameter(name).value

    def _declare_parameters(self) -> None:
        """Gorev, konu, cevre birimi ve grup listesi parametrelerini tanimlar."""
        self._declare('groups', [EMPTY], 'Baslatilacak surec gruplari, sirayla')
        self._declare('planner_id', 'GridBased', 'planner_server eklentisi')
        self._declare('controller_id', 'FollowPath', 'Varsayilan yerel planlayici profili')
        self._declare('goal_checker_id', 'general_goal_checker', 'Varsayilan hedef denetleyici')
        self._declare('progress_checker_id', 'progress_checker', 'Ilerleme denetleyici')
        self._declare('elevator_controller_id', 'ElevatorApproach', 'Asansor profili')
        self._declare('elevator_goal_checker_id', 'precise_goal_checker', 'Asansor hedef denetleyici')
        self._declare('blocked_timeout_s', 30.0, 'Monitor durdururken bekleme [s]')
        self._declare('max_retries', 3, 'Yeniden plan siniri')
        self._declare('retry_delay_s', 2.0, 'Yeniden plandan once bekleme [s]')
        self._declare('settle_timeout_s', 20.0, 'Lokalizasyonun oturmasi icin sure [s]')
        self._declare('settle_max_xy_variance', 0.05, 'Oturmus sayilan xy varyansi [m^2]')
        self._declare('settle_max_yaw_variance', 0.05, 'Oturmus sayilan yaw varyansi [rad^2]')
        self._declare('monitor_state_timeout_s', 1.0, 'Monitor durumu bayatlama suresi [s]')
        self._declare('motion_health_timeout_s', 1.0, 'motion_health bayatlama suresi [s]')
        self._declare('stuck_action_enabled', False, 'Takilma bildirimi gorevi kessin mi')
        self._declare('boxed_in_recovery_enabled', True, 'Kose kilidinde donus kurtarmasi yapilsin mi')
        self._declare('max_turnarounds', 2, 'Bir hedef icin en fazla donus kurtarmasi')
        self._declare('teleop_hold_s', 2.0, 'Son kol komutundan sonra MANUAL kalma suresi [s]')
        self._declare('lifecycle_poll_s', 2.0, 'Lifecycle yoneticisi sorgu araligi [s]')
        self._declare('goal_topic', '/goal_pose', 'Hedef konusu (RViz 2D Goal Pose)')
        self._declare('elevator_goal_topic', '/agv_manager/elevator_goal', 'Asansor hedefi')
        self._declare('teleop_topic', '/cmd_vel_teleop', 'Kol komutu konusu')
        self._declare('monitor_state_topic', '/agv_collision_monitor/state', 'MonitorState')
        self._declare('motion_health_topic', '/motion_health', 'MotionHealth')
        self._declare('amcl_pose_topic', '/amcl_pose', 'AMCL pozu')
        self._declare('state_topic', '/agv_manager/state', 'ManagerState (transient_local)')
        self._declare('light_topic', '/plc/light', 'plc_driver isik konusu')
        self._declare('buzzer_topic', '/plc/buzzer', 'plc_driver siren konusu')
        for mode in Mode:
            key = mode.name.lower()
            self._declare(f'light_{key}', 'off', f'{key} modunda isik')
            self._declare(f'buzzer_{key}', False, f'{key} modunda siren')

    def _read_groups(self) -> List[GroupConfig]:
        """Grup tanimlarini parametrelerden okur; saglik kurallarini group_rules'a yazar.

        Returns:
            Grup tanimlari, baslatma sirasiyla.
        """
        configs = []
        for name in [group for group in self._value('groups') if group != EMPTY]:
            self._declare(f'{name}.command', [EMPTY], 'Grubun komutu')
            self._declare(f'{name}.required_nodes', [EMPTY], 'ROS grafinda olmasi gereken dugumler')
            self._declare(f'{name}.health_topics', [EMPTY], 'Taze kalmasi gereken konular')
            self._declare(f'{name}.health_timeout_s', 2.0, 'Konu bayatlama suresi [s]')
            self._declare(f'{name}.lifecycle_managers', [EMPTY], 'Aktif olmasi gereken yoneticiler')
            self._declare(f'{name}.startup_grace_s', 30.0, 'Acilis icin taninan sure [s]')
            self._declare(f'{name}.unhealthy_grace_s', 2.0, 'Calisirken bozuk kalma suresi [s]')
            self._declare(f'{name}.max_restarts', 3, 'Ust uste yeniden baslatma siniri')
            self._declare(f'{name}.restart_backoff_s', 3.0, 'Yeniden baslatma beklemesi [s]')
            self._declare(f'{name}.auto_restart', True, 'Bozulunca yeniden baslatilsin mi')
            self.group_rules[name] = {
                key: [item for item in self._value(f'{name}.{key}') if item != EMPTY]
                for key in ('required_nodes', 'health_topics', 'lifecycle_managers')}
            self.group_rules[name]['timeout_s'] = self._value(f'{name}.health_timeout_s')
            configs.append(GroupConfig(
                name=name, command=expand_command(self._value(f'{name}.command')),
                startup_grace_s=self._value(f'{name}.startup_grace_s'),
                unhealthy_grace_s=self._value(f'{name}.unhealthy_grace_s'),
                max_restarts=self._value(f'{name}.max_restarts'),
                restart_backoff_s=self._value(f'{name}.restart_backoff_s'),
                auto_restart=self._value(f'{name}.auto_restart')))
        return configs

    # ---------------------------------------------------------------- arayuzler

    def _create_interfaces(self) -> None:
        """Abonelikleri, yayinlari, action ve servis uclarini olusturur."""
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(ManagerState, self._value('state_topic'), latched)
        self.light_pub = self.create_publisher(String, self._value('light_topic'), 10)
        self.buzzer_pub = self.create_publisher(Bool, self._value('buzzer_topic'), 10)
        self.create_subscription(PoseStamped, self._value('goal_topic'), self.on_goal_pose, 10)
        self.create_subscription(
            PoseStamped, self._value('elevator_goal_topic'), self.on_elevator_goal, 10)
        self.create_subscription(Twist, self._value('teleop_topic'), self.on_teleop, 10)
        self.create_subscription(
            MonitorState, self._value('monitor_state_topic'), self.on_monitor_state, 10)
        self.create_subscription(
            MotionHealth, self._value('motion_health_topic'), self.on_motion_health, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, self._value('amcl_pose_topic'), self.on_amcl_pose, latched)
        self.plan_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.follow_client = ActionClient(self, FollowPath, 'follow_path')
        self.recover_client = ActionClient(self, Recover, '/agv_recovery/recover')
        self.profile_client = self.create_client(
            SetMonitorProfile, '/agv_collision_monitor/set_profile')
        self.create_service(Trigger, '~/acknowledge', self.on_acknowledge)
        self.navigate_server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', execute_callback=self.execute_navigate,
            goal_callback=self.on_navigate_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)
        for rules in self.group_rules.values():
            for manager in rules['lifecycle_managers']:
                self.manager_clients[manager] = self.create_client(
                    Trigger, f'/{manager}/is_active')

    # ---------------------------------------------------------------- girdiler

    def on_teleop(self, _: Twist) -> None:
        """Kol komutunun geldigi ani saklar; udp_teleop yalniz silahliyken yayinlar."""
        self.last_teleop_s = time.monotonic()

    def on_monitor_state(self, message: MonitorState) -> None:
        """Monitorun son durumunu saklar.

        Args:
            message: Monitor durumu.
        """
        self.monitor_state = message.state
        self.monitor_seen_s = time.monotonic()

    def on_motion_health(self, message: MotionHealth) -> None:
        """Takilma sinifini saklar.

        Args:
            message: Hareket sagligi.
        """
        self.stuck_class = message.classification
        self.stuck_seen_s = time.monotonic()

    def on_amcl_pose(self, message: PoseWithCovarianceStamped) -> None:
        """Poz kovaryansindan lokalizasyonun oturup oturmadigini cikarir.

        Args:
            message: AMCL pozu.
        """
        covariance = message.pose.covariance
        xy_limit = self._value('settle_max_xy_variance')
        self.is_localized = (
            covariance[COVARIANCE_X] < xy_limit and covariance[COVARIANCE_Y] < xy_limit
            and covariance[COVARIANCE_YAW] < self._value('settle_max_yaw_variance'))

    def on_goal_pose(self, message: PoseStamped) -> None:
        """Normal surus hedefini baslatir.

        Args:
            message: Hedef poz.
        """
        self.start_goal(message, self._value('controller_id'), self._value('goal_checker_id'))

    def on_elevator_goal(self, message: PoseStamped) -> None:
        """Asansor profiliyle (pivotsuz, hassas) hedef baslatir.

        Args:
            message: Kabin icindeki hedef poz.
        """
        self.start_goal(message, self._value('elevator_controller_id'),
                        self._value('elevator_goal_checker_id'))

    def on_acknowledge(self, _: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """Operator onayi: yardim cagrisini kapatir ve FAILED gruplari yeniden dener.

        Args:
            _: Bos istek.
            response: Doldurulacak cevap.

        Returns:
            Cevap.
        """
        response.success = self.system.acknowledge()
        response.message = 'yardim cagrisi kapatildi' if response.success else 'acik cagri yok'
        self.supervisor.reset_failed(time.monotonic())
        return response

    # ---------------------------------------------------------------- gorev

    def start_goal(self, pose: PoseStamped, controller_id: str, goal_checker_id: str) -> bool:
        """Yeni hedefi kabul eder ve gorev makinesini baslatir.

        Args:
            pose: Hedef poz (map).
            controller_id: Yerel planlayici profili.
            goal_checker_id: Hedef denetleyici.

        Returns:
            Hedef kabul edildiyse True; sistem otonom surmeye uygun degilse False.
        """
        if self.system.mode in BLOCKING_MODES:
            self.get_logger().warning(f'hedef reddedildi: mod {self.system.mode.name}')
            return False
        self.goal, self.controller_id, self.goal_checker_id = pose, controller_id, goal_checker_id
        self.dispatch(Event.GOAL)
        return True

    def dispatch(self, event: Event) -> None:
        """Olayi gorev makinesine verir ve dondurdugu eylemleri uygular.

        Args:
            event: Olay.
        """
        before = self.task.state
        actions = self.task.handle(event, time.monotonic())
        if self.task.state is not before:
            self.get_logger().info(
                f'gorev: {before.name} -> {self.task.state.name} ({self.task.message})')
        if event in (Event.GOAL, Event.CANCEL):
            self.sequence += 1
        appliers = {
            Action.REQUEST_PLAN: self.request_plan,
            Action.START_FOLLOW: self.start_follow,
            Action.CANCEL_FOLLOW: self.cancel_follow,
            Action.START_RECOVERY: self.start_recovery,
            Action.CANCEL_RECOVERY: self.cancel_recovery,
            Action.SET_PROFILE_NAV: lambda: self.set_profile(SetMonitorProfile.Request.PROFILE_NAV),
            Action.SET_PROFILE_RECOVERY:
                lambda: self.set_profile(SetMonitorProfile.Request.PROFILE_RECOVERY),
            Action.CALL_HELP: lambda: self.system.request_help(self.task.message),
        }
        for action in actions:
            appliers[action]()

    def request_plan(self) -> None:
        """planner_server'dan hedefe yol ister; sunucu yoksa plan basarisiz sayilir."""
        if not self.plan_client.server_is_ready():
            self.get_logger().error('compute_path_to_pose sunucusu yok')
            self.dispatch(Event.PLAN_FAILED)
            return
        request = ComputePathToPose.Goal(
            goal=self.goal, planner_id=self._value('planner_id'), use_start=False)
        sequence = self.sequence
        self.plan_client.send_goal_async(request).add_done_callback(
            lambda future: self._on_plan_accepted(future, sequence))

    def _on_plan_accepted(self, future: Future, sequence: int) -> None:
        """Plan istegi kabul edildiyse sonucunu bekler.

        Args:
            future: Hedef kabul cevabi.
            sequence: Istegin ait oldugu gorev sirasi.
        """
        handle = future.result()
        if sequence != self.sequence:
            return
        if not handle.accepted:
            self.dispatch(Event.PLAN_FAILED)
            return
        handle.get_result_async().add_done_callback(
            lambda result: self._on_plan_result(result, sequence))

    def _on_plan_result(self, future: Future, sequence: int) -> None:
        """Plan sonucunu gorev makinesine bildirir.

        Args:
            future: Action sonucu.
            sequence: Istegin ait oldugu gorev sirasi.
        """
        if sequence != self.sequence:
            return
        wrapped = future.result()
        if wrapped.status == GoalStatus.STATUS_SUCCEEDED and wrapped.result.path.poses:
            self.path = wrapped.result.path
            self.dispatch(Event.PLAN_OK)
        else:
            self.dispatch(Event.PLAN_FAILED)

    def start_follow(self) -> None:
        """controller_server'a yolu secili profille izletir."""
        if not self.follow_client.server_is_ready():
            self.get_logger().error('follow_path sunucusu yok')
            self.dispatch(Event.FOLLOW_FAILED)
            return
        request = FollowPath.Goal(
            path=self.path, controller_id=self.controller_id,
            goal_checker_id=self.goal_checker_id,
            progress_checker_id=self._value('progress_checker_id'))
        sequence = self.sequence
        self.follow_handle = None
        self.follow_client.send_goal_async(request).add_done_callback(
            lambda future: self._on_follow_accepted(future, sequence))

    def _on_follow_accepted(self, future: Future, sequence: int) -> None:
        """FollowPath kabul edildiyse tutamaci saklar; gorev degistiyse hemen iptal eder.

        Args:
            future: Hedef kabul cevabi.
            sequence: Istegin ait oldugu gorev sirasi.
        """
        handle = future.result()
        if not handle.accepted:
            if sequence == self.sequence:
                self.dispatch(Event.FOLLOW_FAILED)
            return
        if sequence != self.sequence or self.task.state not in (
                TaskState.FOLLOW, TaskState.BLOCKED):
            handle.cancel_goal_async()
            return
        self.follow_handle = handle
        handle.get_result_async().add_done_callback(
            lambda result: self._on_follow_result(result, handle))

    def _on_follow_result(self, future: Future, handle) -> None:
        """FollowPath sonucunu bildirir; kendi iptal ettigimiz hedefin sonucu yok sayilir.

        Args:
            future: Action sonucu.
            handle: Sonucun ait oldugu hedef tutamaci.
        """
        if handle is not self.follow_handle:
            return
        self.follow_handle = None
        wrapped = future.result()
        if wrapped.status == GoalStatus.STATUS_SUCCEEDED:
            self.dispatch(Event.FOLLOW_DONE)
            return
        error_msg = wrapped.result.error_msg
        self.get_logger().warning(f'follow_path basarisiz ({wrapped.result.error_code}): {error_msg}')
        # Jazzy controller_server error_msg'i doldurmuyor; agv_local_planner kose kilidini
        # ControllerTimedOut ile bildirir, burada sonuc kodundan taninir.
        is_boxed_in = (wrapped.result.error_code == FollowPath.Result.CONTROLLER_TIMED_OUT
                       or 'BOXED_IN' in error_msg)
        if is_boxed_in and self._value('boxed_in_recovery_enabled'):
            self.dispatch(Event.BOXED_IN)
        else:
            self.dispatch(Event.FOLLOW_FAILED)

    def cancel_follow(self) -> None:
        """Suren FollowPath hedefini iptal eder."""
        if self.follow_handle is not None:
            self.follow_handle.cancel_goal_async()
            self.follow_handle = None

    def start_recovery(self) -> None:
        """agv_recovery'den takilma sinifina gore kurtarma manevrasi ister."""
        if not self.recover_client.server_is_ready():
            self.dispatch(Event.RECOVER_FAILED)
            return
        sequence = self.sequence
        self.recover_handle = None
        self.recover_client.send_goal_async(Recover.Goal(
            reason=int(self.task.recover_reason),
            classification=self.stuck_class)).add_done_callback(
                lambda future: self._on_recover_accepted(future, sequence))

    def _on_recover_accepted(self, future: Future, sequence: int) -> None:
        """Kurtarma kabul edildiyse sonucunu bekler.

        Args:
            future: Hedef kabul cevabi.
            sequence: Istegin ait oldugu gorev sirasi.
        """
        handle = future.result()
        if not handle.accepted:
            if sequence == self.sequence:
                self.dispatch(Event.RECOVER_FAILED)
            return
        if sequence != self.sequence:
            handle.cancel_goal_async()
            return
        self.recover_handle = handle
        handle.get_result_async().add_done_callback(
            lambda result: self._on_recover_result(result, handle))

    def _on_recover_result(self, future: Future, handle) -> None:
        """Kurtarma sonucunu bildirir.

        Args:
            future: Action sonucu.
            handle: Sonucun ait oldugu hedef tutamaci.
        """
        if handle is not self.recover_handle:
            return
        self.recover_handle = None
        wrapped = future.result()
        freed = wrapped.status == GoalStatus.STATUS_SUCCEEDED and wrapped.result.freed
        self.dispatch(Event.RECOVER_OK if freed else Event.RECOVER_FAILED)

    def cancel_recovery(self) -> None:
        """Suren kurtarma manevrasini iptal eder."""
        if self.recover_handle is not None:
            self.recover_handle.cancel_goal_async()
            self.recover_handle = None

    def set_profile(self, profile: int) -> None:
        """Monitor profilini degistirir; monitor yoksa uyarir.

        Args:
            profile: SetMonitorProfile.Request.PROFILE_* degeri.
        """
        if not self.profile_client.service_is_ready():
            self.get_logger().warning('monitor profil servisi yok')
            return
        self.profile_client.call_async(SetMonitorProfile.Request(profile=profile))

    # ---------------------------------------------------------------- navigate_to_pose

    def on_navigate_goal(self, _: NavigateToPose.Goal) -> int:
        """navigate_to_pose hedefini sistem otonom surmeye uygunsa kabul eder.

        Returns:
            Kabul ya da ret.
        """
        if self.system.mode in BLOCKING_MODES:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def execute_navigate(self, goal_handle) -> NavigateToPose.Result:
        """navigate_to_pose hedefini gorev makinesiyle yurutur ve bitisini bekler.

        Args:
            goal_handle: Sunucu tarafindaki hedef tutamaci.

        Returns:
            Bos sonuc; durum tutamac uzerinden bildirilir.
        """
        if self.navigate_future is not None and not self.navigate_future.done():
            self.navigate_future.set_result(TaskState.NONE)
        if not self.start_goal(goal_handle.request.pose, self._value('controller_id'),
                               self._value('goal_checker_id')):
            goal_handle.abort()
            return NavigateToPose.Result()
        waiter = Future()
        self.navigate_future = waiter
        self.navigate_handle = goal_handle
        final_state = await waiter
        if final_state is TaskState.DONE:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return NavigateToPose.Result()

    def _finish_navigate_goal(self) -> None:
        """Gorev bittiyse ya da istemci iptal istediyse bekleyen action'i sonlandirir."""
        if self.navigate_future is None or self.navigate_future.done():
            return
        if self.navigate_handle.is_cancel_requested and self.task.is_active:
            self.dispatch(Event.CANCEL)
        if not self.task.is_active:
            self.navigate_future.set_result(self.task.state)

    # ---------------------------------------------------------------- saglik

    def _watch_topic(self, topic: str) -> None:
        """Saglik konusuna, tipi ROS grafindan ogrenilince abone olur.

        Args:
            topic: Konu adi.
        """
        if topic in self.topic_subscriptions:
            return
        types = dict(self.get_topic_names_and_types()).get(topic)
        if not types:
            return
        self.topic_subscriptions[topic] = self.create_subscription(
            get_message(types[0]), topic,
            lambda _, name=topic: self.topic_seen_s.__setitem__(name, time.monotonic()),
            qos_profile_sensor_data)

    def _poll_lifecycle_managers(self, now_s: float) -> None:
        """Lifecycle yoneticilerine is_active sorusunu araliklarla sorar.

        Args:
            now_s: Tekduze saat [s].
        """
        if now_s - self.last_lifecycle_poll_s < self._value('lifecycle_poll_s'):
            return
        self.last_lifecycle_poll_s = now_s
        for manager, client in self.manager_clients.items():
            if not client.service_is_ready():
                continue
            client.call_async(Trigger.Request()).add_done_callback(
                lambda future, name=manager: self.manager_active.__setitem__(
                    name, (future.result().success, time.monotonic())))

    def _group_health(self, name: str, now_s: float, nodes: set) -> GroupHealth:
        """Bir grubun saglik kurallarini degerlendirir.

        Args:
            name: Grup adi.
            now_s: Tekduze saat [s].
            nodes: ROS grafindaki dugum adlari.

        Returns:
            Bozuk kurallarin listesi.
        """
        rules = self.group_rules[name]
        problems = [f'dugum yok: {node}' for node in rules['required_nodes'] if node not in nodes]
        for topic in rules['health_topics']:
            self._watch_topic(topic)
            if now_s - self.topic_seen_s.get(topic, float('-inf')) > rules['timeout_s']:
                problems.append(f'konu bayat: {topic}')
        stale_s = 3.0 * self._value('lifecycle_poll_s')
        for manager in rules['lifecycle_managers']:
            active, seen_s = self.manager_active.get(manager, (False, float('-inf')))
            if not active or now_s - seen_s > stale_s:
                problems.append(f'aktif degil: {manager}')
        return GroupHealth(problems)

    # ---------------------------------------------------------------- dongu

    def on_tick(self) -> None:
        """Ana dongu: gruplari denetler, gorevi ilerletir, modu secer, durumu yayinlar."""
        now_s = time.monotonic()
        self._poll_lifecycle_managers(now_s)
        nodes = set(self.get_node_names())
        health = {name: self._group_health(name, now_s, nodes) for name in self.supervisor.names}
        for message in self.supervisor.tick(now_s, health):
            self.get_logger().warning(message)
        self._feed_task_events(now_s)
        mode = self.system.update(SystemInputs(
            all_groups_running=self.supervisor.all_running,
            any_group_failed=self.supervisor.any_failed,
            teleop_active=now_s - self.last_teleop_s < self._value('teleop_hold_s'),
            task_state=self.task.state))
        if mode in BLOCKING_MODES and self.task.is_active:
            self.get_logger().warning(f'gorev iptal: mod {mode.name}')
            self.dispatch(Event.CANCEL)
        self._finish_navigate_goal()
        self._publish_peripherals(mode, now_s)
        self._publish_state(mode)

    def _feed_task_events(self, now_s: float) -> None:
        """Monitor, takilma ve lokalizasyon bilgisini gorev olaylarina cevirir.

        Ozel dugum yoksa (durumu bayatsa) ilgili dal devre disidir: monitor yoksa BLOCKED,
        motion_health yoksa STUCK olusmaz.

        Args:
            now_s: Tekduze saat [s].
        """
        self.task.config.recovery_available = self.recover_client.server_is_ready()
        monitor_fresh = now_s - self.monitor_seen_s < self._value('monitor_state_timeout_s')
        is_stopped = monitor_fresh and self.monitor_state == MonitorState.STATE_STOPPED
        if self.task.state is TaskState.FOLLOW and is_stopped:
            self.dispatch(Event.MONITOR_STOPPED)
        elif self.task.state is TaskState.BLOCKED and not is_stopped:
            self.dispatch(Event.MONITOR_CLEAR)
        health_fresh = now_s - self.stuck_seen_s < self._value('motion_health_timeout_s')
        is_stuck = health_fresh and self.stuck_class != 0
        if is_stuck != self.was_stuck:
            self.was_stuck = is_stuck
            self.get_logger().warning(
                f'motion_health sinifi: {self.stuck_class if is_stuck else 0} '
                f'(gorev {self.task.state.name})')
        if (self.task.state is TaskState.FOLLOW and is_stuck
                and self._value('stuck_action_enabled')):
            self.dispatch(Event.STUCK_DETECTED)
        if self.task.state is TaskState.SETTLE and self.is_localized:
            self.dispatch(Event.LOCALIZED)
        self.dispatch(Event.TICK)

    def _publish_peripherals(self, mode: Mode, now_s: float) -> None:
        """Modun isik ve siren komutunu degisince ve araliklarla yeniden yayinlar.

        plc_driver yeniden baslarsa son komutu kaybeder; aralikli yayin onu geri getirir.

        Args:
            mode: Sistem modu.
            now_s: Tekduze saat [s].
        """
        command = self.peripherals.select(mode)
        if command == self.last_peripheral and now_s - self.last_peripheral_s < PERIPHERAL_REFRESH_S:
            return
        self.last_peripheral, self.last_peripheral_s = command, now_s
        self.light_pub.publish(String(data=command.light))
        self.buzzer_pub.publish(Bool(data=command.buzzer))

    def _publish_state(self, mode: Mode) -> None:
        """Mod, gorev ve grup durumlarini yayinlar.

        Args:
            mode: Sistem modu.
        """
        state = ManagerState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.mode = int(mode)
        state.task_state = int(self.task.state)
        if self.goal is not None:
            state.goal = self.goal
        state.controller_id = self.controller_id
        state.retry_count = self.task.retry_count
        state.group_names = self.supervisor.names
        state.group_states = [int(self.supervisor.state(name)) for name in self.supervisor.names]
        state.group_restarts = [self.supervisor.restarts(name) for name in self.supervisor.names]
        state.message = self.system.help_reason or self.task.message
        if self.was_stuck:
            state.message += f' [motion_health sinifi {self.stuck_class}]'
        self.state_pub.publish(state)

    def shut_down(self) -> None:
        """Gorevi keser ve tum surec gruplarini kapatir."""
        self.cancel_follow()
        self.cancel_recovery()
        self.runner.stop_all()


def main(args: List[str] = None) -> None:
    """Dugumu baslatir; kapanirken tum surec gruplarini da kapatir.

    Args:
        args: Komut satiri argumanlari; None ise sys.argv.
    """
    rclpy.init(args=args)
    node = ManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shut_down()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
