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

from dataclasses import replace
import math
import os
import re
import signal
import time
from typing import Dict, List, Optional

from action_msgs.msg import GoalStatus
from agv_manager.core.background import BackgroundJob
from agv_manager.core.building import load as load_building_model
from agv_manager.core.detour import is_detour_acceptable, path_length_m, remaining_length_m
from agv_manager.core.elevator_frame import plan_arrival
from agv_manager.core.field_mode import (
    FieldInputs, FieldMode, FieldModeConfig, FieldModeController, is_in_any_polygon,
    PLC_COMMAND_NAMES)
from agv_manager.core.gate_route import (
    gate_containing, GateCrossing, plan_crossing, plan_exit)
from agv_manager.core.health_gate import (
    CLASS_PATH_BLOCKED, CLASS_SLIP_BOTH, HealthSample, is_wheel_untrusted, StuckConfirmer,
    StuckRules)
from agv_manager.core.health_log import HealthLog
from agv_manager.core.motor_power import (
    MotorEvent, MotorInputs, MotorPowerConfig, MotorPowerMonitor)
from agv_manager.core.nav_startup import NavStartup, StartupAction, StartupConfig, StartupInputs
from agv_manager.core.nav_task_fsm import Action, Event, NavTaskFsm, TaskConfig, TaskState
from agv_manager.core.peripherals import PeripheralTable
from agv_manager.core.pivot_slip import PivotSlipDetector
from agv_manager.core.pose_store import is_restorable, load_pose, save_pose, SavedPose
from agv_manager.core.recovery_report import (
    health_text, reason_text, RecoveryNarrator, stuck_text)
from agv_manager.core.scan_match import (
    find_better_pose, LidarMount, OccupancyMatcher, required_match, scan_points_in_base,
    search_best_pose, SearchRules, SearchWindow)
from agv_manager.core.supervisor import GroupConfig, GroupHealth, GroupState, Supervisor
from agv_manager.core.system_fsm import (
    BLOCKING_MODES, Mode, SystemFsm, SystemInputs, TaskPolicy)
from agv_manager.nodes.detour_client import DetourClient
from agv_manager.nodes.elevator_client import ElevatorClient
from agv_manager.nodes.leftover import find_conflicts
from agv_manager.nodes.map_switch import MapSwitch
from agv_manager.nodes.mission_client import MissionClient
from agv_manager.nodes.operator_api import OperatorApi, REASON_NAMES
from agv_manager.nodes.process_runner import SubprocessRunner
from agv_manager.nodes.recovery_flow import RecoveryFlow
from agv_nav_msgs.action import Recover
from agv_nav_msgs.msg import (
    Address, AddressList, FieldMode as FieldModeMsg, ManagerState, MonitorState, MotionHealth)
from agv_nav_msgs.srv import ElevatorCommand, GoToAddress, SetMap, SetMonitorProfile
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from navigation.core.map_bundle import (
    BundleError, find_address, load_bundle, MapBundle)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, SetBool, Trigger
import yaml

SHARE_TOKEN = re.compile(r'\$\(share ([A-Za-z0-9_]+)\)')
TICK_PERIOD_S = 0.1
PERIPHERAL_REFRESH_S = 1.0
EMPTY = ''   # rcl bos YAML listesini reddeder; bos liste yerine [''] yazilir ve burada ayiklanir
COVARIANCE_X, COVARIANCE_Y, COVARIANCE_YAW = 0, 7, 35


def expand_command(command: List[str], substitutions: Optional[Dict[str, str]] = None
                   ) -> List[str]:
    """Komuttaki $(share paket), $(ad) ve ~ ifadelerini acar.

    Args:
        command: manager.yaml'daki komut.
        substitutions: $(ad) yerine konacak degerler (ornek: map_id, maps_root).

    Returns:
        Yollari acilmis komut.
    """
    expanded = []
    for word in command:
        for key, value in (substitutions or {}).items():
            word = word.replace(f'$({key})', value)
        word = SHARE_TOKEN.sub(lambda match: get_package_share_directory(match.group(1)), word)
        expanded.append(os.path.expanduser(word) if word.startswith('~') else
                        word.replace(':=~', ':=' + os.path.expanduser('~')))
    return expanded


def command_argument(command: List[str], name: str) -> str:
    """Launch komutundaki `ad:=deger` argumaninin degerini dondurur.

    Args:
        command: Acilmis komut.
        name: Arguman adi.

    Returns:
        Deger; yoksa bos.
    """
    prefix = name + ':='
    return next((word[len(prefix):] for word in command if word.startswith(prefix)), '')


def read_lidar_mount() -> LidarMount:
    """Lidar montajini tek kaynagindan (description/config/robot.yaml) okur.

    Returns:
        Montaj; roll pi'ye yakinsa ters monte.
    """
    robot_file = os.path.join(get_package_share_directory('description'), 'config', 'robot.yaml')
    with open(robot_file) as handle:
        lidar = yaml.safe_load(handle)['lidar']
    return LidarMount(float(lidar['x']), float(lidar['y']), float(lidar['yaw']),
                      math.cos(float(lidar['roll'])) < 0.0)


def yaw_of(orientation) -> float:
    """Dortlukten (quaternion) duzlem yonunu [rad] dondurur."""
    return math.atan2(2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
                      1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2))


class ManagerNode(Node):
    """Sistemin tek karar noktasi: gruplari denetler, gorevi yurutur, cevre birimlerini surer."""

    def __init__(self) -> None:
        """Parametreleri okur, cekirdek nesneleri ve ROS arayuzlerini kurar, gruplari baslatir."""
        super().__init__('agv_manager')
        self._declare_parameters()
        self.bundle: Optional[MapBundle] = None
        self._restore_last_map()
        self._load_bundle()
        self.runner = SubprocessRunner(
            lambda text: self.get_logger().error(text))
        self.group_rules: Dict[str, dict] = {}
        self.supervisor = Supervisor(self._read_groups(), self.runner)
        self.task = NavTaskFsm(TaskConfig(
            blocked_timeout_s=self._value('blocked_timeout_s'),
            max_retries=self._value('max_retries'),
            retry_delay_s=self._value('retry_delay_s'),
            settle_timeout_s=self._value('settle_timeout_s'),
            max_turnarounds=self._value('max_turnarounds'),
            turn_strike=self._value('turn_strike_enabled'),
            recovery_reset_distance_m=self._value('recovery_reset_distance_m'),
            suspend_max_s=self._value('suspend_max_s'),
            check_localization=self._value('relocalize_enabled'),
            max_relocalizations=self._value('max_relocalizations'),
            max_relocalize_turns=self._value('max_relocalize_turns'),
            relocalize_timeout_s=self._value('relocalize_timeout_s'),
            dodge_after_s=self._value('dodge_after_s'),
            max_detours=self._value('max_detours'),
            max_gate_exits=self._value('max_gate_exits'),
            post_recovery_check_s=self._value('post_recovery_check_s'),
            stuck_window_s=self._value('stuck_window_s'),
            max_stuck_recoveries=self._value('max_stuck_recoveries'),
            hold_on_stuck=self._value('recovery_test_mode'),
            check_arrival=(self._value('relocalize_enabled')
                           and self._value('arrival_check_enabled')),
            max_arrival_checks=self._value('max_arrival_checks')))
        self.stuck_confirmer = StuckConfirmer(StuckRules(
            classes=self._value('stuck_classes'),
            stall_linear_min=self._value('slip_linear_min'),
            stall_confirm_s=self._value('stuck_confirm_s'),
            stall_window_s=self._value('stuck_confirm_window_s'),
            slip_ratio=self._value('stuck_slip_ratio'),
            slip_yaw_max=self._value('stuck_slip_yaw_max'),
            slip_confirm_s=self._value('stuck_slip_confirm_s'),
            slip_window_s=self._value('stuck_slip_window_s'),
            noprogress_ratio=self._value('stuck_noprogress_ratio'),
            noprogress_confirm_s=self._value('stuck_noprogress_confirm_s'),
            noprogress_window_s=self._value('stuck_noprogress_window_s'),
            min_wheel_mps=self._value('stuck_min_wheel_speed')))
        self.pivot_slip = PivotSlipDetector(
            ratio=self._value('pivot_slip_ratio'), window_s=self._value('pivot_slip_window_s'),
            hold_s=self._value('pivot_slip_hold_s'),
            min_turn_rad=self._value('pivot_slip_min_turn_rad'),
            max_linear_mps=self._value('field_pivot_linear_max'))
        self.confirmed_stuck_class = 0    # son onaylanan takilma; kurtarma merdiveni bunu alir
        self.narrator = RecoveryNarrator()
        self.search_window = SearchWindow(
            xy_range_m=self._value('relocalize_xy_range_m'),
            yaw_range_rad=math.radians(self._value('relocalize_yaw_range_deg')))
        self.back_window = replace(
            self.search_window, back_range_m=self._value('relocalize_back_range_m'),
            xy_step_m=self._value('relocalize_back_step_m'),
            forward_range_m=self._value('relocalize_forward_range_m'))
        # Bekleyen durgun konum kontrolu: (baslangic [s], arama yapilsin mi, AMCL guncellendi mi).
        self.loc_check: Optional[list] = None
        self.search_job = BackgroundJob()
        self.wheel_twist = (0.0, 0.0)
        self.last_scan_s = float('-inf')
        self.scan_subscription = None
        self.system = SystemFsm()
        self.motor = MotorPowerMonitor(MotorPowerConfig(
            detect_s=self._value('motor_loss_detect_s'),
            restore_s=self._value('motor_restore_s'),
            sleep_after_s=self._value('motor_loss_sleep_after_s'),
            startup_grace_s=self._value('motor_startup_grace_s')), time.monotonic())
        self.last_amcl_message: Optional[PoseWithCovarianceStamped] = None
        self.peripherals = PeripheralTable(
            {mode.name.lower(): self._value(f'light_{mode.name.lower()}') for mode in Mode},
            {mode.name.lower(): self._value(f'buzzer_{mode.name.lower()}') for mode in Mode})
        self.field = FieldModeController(FieldModeConfig(
            normal_speed_mps=self._value('field_normal_speed'),
            wide_speed_mps=self._value('field_wide_speed'),
            wide_enabled=self._value('field_wide_enabled'),
            pivot_linear_max_mps=self._value('field_pivot_linear_max'),
            pivot_release_s=self._value('field_pivot_release_s'),
            pivot_max_s=self._value('field_pivot_max_s'),
            speed_tolerance_mps=self._value('field_speed_tolerance'),
            wide_enter_speed_mps=self._value('field_wide_enter_speed'),
            wide_exit_speed_mps=self._value('field_wide_exit_speed'),
            wide_enter_omega_rad_s=self._value('field_wide_enter_omega'),
            wide_exit_omega_rad_s=self._value('field_wide_exit_omega'),
            wide_enter_delay_s=self._value('field_wide_enter_delay_s'),
            wide_approach_speed_mps=self._value('field_wide_approach_speed')))
        self.plc_field_state = ''
        self.pivot_requested = False
        self.in_fast_zone = False
        self._apply_zones()
        # Operator haritayi degistirdi: kayitli poz verilmez, ilk poz arayuzden beklenir.
        self.is_pose_restore_blocked = False
        self.arrival_pose: Optional[SavedPose] = None   # kat gecisinde verilecek ilk poz
        self.last_field_key: Optional[tuple] = None
        self.last_field_publish_s = float('-inf')
        self.goal: Optional[PoseStamped] = None
        self.target_goal: Optional[PoseStamped] = None   # kullanicinin istedigi asil hedef
        self.in_gate_zone = False
        self.gate_route: Optional[GateCrossing] = None
        self.gate_handle = None
        self.controller_id = self._value('controller_id')
        self.goal_checker_id = self._value('goal_checker_id')
        self.path = None
        # Her yeni hedef ve iptalde artar; eski action sonuclari yok sayilir.
        self.sequence = 0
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
        self.health_log = HealthLog(self._value('health_log_dir'))
        self.stuck_seen_s = float('-inf')
        self.was_stuck = False
        self.health = HealthSample()
        self.monitor_message: Optional[MonitorState] = None
        # Operator kurtarmasindan sonra bekleyen konum kontrolunun ani [s].
        self.post_check_due_s: Optional[float] = None
        self.blocked_since_s: Optional[float] = None
        self.is_blocked_checked = False
        self.is_manually_suspended = False
        self.is_pose_searched = False
        self.searched_pose: Optional[SavedPose] = None
        self.is_localized = False
        self.last_peripheral = None
        self.last_peripheral_s = float('-inf')
        self.last_startup_nomotion_s = float('-inf')
        self.startup = NavStartup(StartupConfig(retry_s=self._value('startup_retry_s')))
        self.amcl_pose_seen = False
        self.last_pose_save_s = float('-inf')
        self.pose_file = os.path.expanduser(self._value('pose_file'))
        self.navigation_group_state = GroupState.STARTING
        self.matcher: Optional[OccupancyMatcher] = None
        self.last_scan: Optional[LaserScan] = None
        self.lidar_mount = read_lidar_mount()
        self.last_pose_note = ''
        self._create_interfaces()
        self.operator = OperatorApi(self)
        self.recovery_flow = RecoveryFlow(self)
        self.elevator = ElevatorClient(self)
        self.missions = MissionClient(self)
        self.last_mode: Optional[Mode] = None
        self.detour: Optional[DetourClient] = None
        self.detour_sequence = -1
        # Son kabul edilen dolasmanin baslangic noktasi (map); ilerleme olcumu icin.
        self.detour_start_xy: Optional[tuple] = None
        if self._value('dodge_after_s') > 0.0:
            self.detour = DetourClient(
                self, self._value('detour_planner_node'), self._value('detour_clear_service'),
                self._value('detour_action'), self._value('planner_id'),
                self._value('detour_settle_s'), self._value('detour_timeout_s'))
        self._publish_addresses()
        self._refuse_leftovers()
        self.supervisor.start_all(time.monotonic())
        self.create_timer(TICK_PERIOD_S, self.on_tick)
        self.get_logger().info('gruplar baslatildi: ' + ', '.join(self.supervisor.names))

    def _refuse_leftovers(self) -> None:
        """Gruplarin acacagi dugumlerden biri zaten calisiyorsa acilisi reddeder.

        Raises:
            RuntimeError: Cakisan surec varsa; pid ve komutlari gunluge yazilir.
        """
        names = [node for rules in self.group_rules.values() for node in rules['required_nodes']]
        commands = [self.get_parameter(f'{name}.command').value for name in self.supervisor.names]
        launches = [(words[2], words[3]) for words in commands
                    if len(words) > 3 and words[:2] == ['ros2', 'launch']]
        found = find_conflicts(names, launches, os.environ.get('ROS_DOMAIN_ID', '0'))
        if not found:
            return
        for pid, command in found:
            self.get_logger().fatal(f'cakisan surec: pid {pid}: {command[:160]}')
        raise RuntimeError(
            f'{len(found)} cakisan surec calisiyor (onceki oturum kapanmamis olabilir); sistem '
            'acilmadi. Once bu surecleri kapatin.')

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
        self._declare('elevator_goal_checker_id', 'precise_goal_checker',
                      'Asansor hedef denetleyici')
        self._declare('elevator_nav_goal_checker_id', 'door_goal_checker',
                      'Asansor gorevinde kapi disi ve asansor onune varis denetleyicisi')
        self._declare('blocked_timeout_s', 30.0, 'Monitor durdururken bekleme [s]')
        self._declare('max_retries', 3, 'Yeniden plan siniri')
        self._declare('retry_delay_s', 2.0, 'Yeniden plandan once bekleme [s]')
        self._declare('settle_timeout_s', 20.0, 'Lokalizasyonun oturmasi icin sure [s]')
        self._declare('settle_max_xy_variance', 0.05, 'Oturmus sayilan xy varyansi [m^2]')
        self._declare('settle_max_yaw_variance', 0.05, 'Oturmus sayilan yaw varyansi [rad^2]')
        self._declare('monitor_state_timeout_s', 1.0, 'Monitor durumu bayatlama suresi [s]')
        self._declare('motion_health_timeout_s', 1.0, 'motion_health bayatlama suresi [s]')
        self._declare('stuck_action_enabled', False, 'Takilma bildirimi gorevi kessin mi')
        self._declare('stuck_classes', 5, 'Gorevi kesen kosullar: 1 takilma, 4 lidarla olculen')
        self._declare('stuck_confirm_s', 1.0, 'Alarmin surmesi gereken sure [s]')
        self._declare('stuck_window_s', 30.0, 'Bu surede yinelenirse manevra baslar [s]')
        self._declare('max_stuck_recoveries', 2, 'Bir hedef icin en fazla takilma kurtarmasi')
        self._declare('slip_linear_min', 0.08, 'Anlamli dogrusal artik [m/s]; motion_health nu')
        self._declare('slip_yaw_min', 0.08, 'Anlamli donme artigi [rad/s]; motion_health nu')
        self._declare('stuck_confirm_window_s', 1.5,
                      'Takilma alarm suresinin toplandigi kayan pencere [s]')
        self._declare('stuck_slip_ratio', 0.8, 'Iki teker patinaji: r_slip / teker hizi en az')
        self._declare('stuck_slip_yaw_max', 0.2,
                      'Iki teker sayilan en buyuk teker - jiroskop donme farki [rad/s]')
        self._declare('pivot_slip_hold_s', 0.0,
                      'Yerinde donus patinaji bu kadar surerse takilma sayilir [s]; 0 = kapali')
        self._declare('pivot_slip_ratio', 0.4, 'Jiroskop donusu / teker donusu bunun altinda')
        self._declare('pivot_slip_window_s', 1.0, 'Donus acilarinin toplandigi pencere [s]')
        self._declare('pivot_slip_min_turn_rad', 0.2, 'Pencerede en az teker donusu [rad]')
        self._declare('stuck_slip_confirm_s', 2.5, 'Patinajin toplanmasi gereken suresi [s]')
        self._declare('stuck_slip_window_s', 4.0, 'Patinaj penceresi [s]')
        self._declare('stuck_noprogress_ratio', 0.8, 'Ilerleme yok: r_slip / teker hizi en az')
        self._declare('stuck_noprogress_confirm_s', 2.5,
                      'Ilerlemesizligin toplanmasi gereken suresi [s]')
        self._declare('stuck_noprogress_window_s', 4.0, 'Ilerlemesizlik penceresi [s]')
        self._declare('stuck_min_wheel_speed', 0.15, 'Lidar kosullari icin en dusuk teker hizi')
        self._declare('health_log_dir', '~/.ros/agv_manager/health',
                      'Surus sirasinda motion_health kaydi klasoru; bos = kapali')
        self._declare('odom_hold_topic', '/odom_hold',
                      'Kurtarmada patinaj varken teker ileri hizi sifirlansin (odom_fusion)')
        self._declare('post_recovery_check_s', 5.0,
                      'Kurtarma sonrasi konum kontrolu gecikmesi [s]; 0 kapali')
        self._declare('blocked_check_after_s', 2.0,
                      'Engelde bu kadar bekleyince konum kontrol edilir [s]; 0 kapali')
        self._declare('boxed_in_recovery_enabled', True, 'Kose kilidinde donus kurtarmasi')
        self._declare('max_turnarounds', 2, 'Bir hedef icin en fazla donus kurtarmasi')
        self._declare('goal_check_enabled', False, 'Duvar dibi ve yasak bolge hedefini reddet')
        self._declare('goal_keepout_radius_m', 0.30, 'Hedefin yasak hucreye en az uzakligi [m]')
        self._declare('recovery_reset_distance_m', 0.0,
                      'Bu kadar ilerleyince kurtarma sayaclari sifirlanir [m]; 0 = kapali')
        self._declare('turn_strike_enabled', False,
                      'Sert sallanarak donus (recovery.yaml turn_strike_long_time ile birlikte)')
        self._declare('turn_strike_min_match', 0.35, 'Sert donus adimlari sonrasi en az uyum')
        self._declare('teleop_hold_s', 2.0, 'Son kol komutundan sonra MANUAL kalma suresi [s]')
        self._declare('manual_resume_delay_s', 3.0,
                      'Kol susunca askidaki gorevin surmesi icin bekleme [s]')
        self._declare('suspend_max_s', 600.0, 'Askidaki gorevin en uzun bekleme suresi [s]')
        self._declare('drive_group', 'drive',
                      'Surucu grubu; motor gucu kesikken teker verisi aranmaz')
        self._declare('motor_driver_node', 'roboteq_driver', 'Guc kesikken de canli kalan surucu')
        self._declare('motor_odom_topic', '/wheel_odom', 'Teker verisi; susarsa motor gucu kesik')
        self._declare('motor_loss_detect_s', 1.0, 'Teker verisi bu kadar bayatsa guc kesik [s]')
        self._declare('motor_restore_s', 1.0, 'Guc geldi sayilmasi icin tazelik suresi [s]')
        self._declare('motor_loss_sleep_after_s', 60.0,
                      'Guc bu kadar kesik kalirsa gruplar uyutulur [s]; 0 kapali')
        self._declare('motor_startup_grace_s', 20.0, 'Acilista teker verisi icin bekleme [s]')
        self._declare('motor_loss_sleep_groups', ['navigation', 'localization'],
                      'Motor gucu uzun sure kesikken kapatilan gruplar, kapatma sirasiyla')
        self._declare('relocalize_enabled', True,
                      'Yeniden plandan once robot dururken konumu kontrol et ve duzelt')
        self._declare('relocalize_wall_clearance_m', 0.25,
                      'Aranan pozun duvara en az uzakligi [m]')
        self._declare('relocalize_jump_m', 0.3, 'Bundan uzak duzeltme sicrama sayilir [m]')
        self._declare('relocalize_jump_min_match', 0.55, 'Sicrama icin gereken en az uyum')
        self._declare('odom_hold_only_without_lidar', False,
                      'Lidar olcumu gecerliyken teker hizi tutulmaz (slip_gate duzeltir)')
        self._declare('recovery_apply_pose', True,
                      'Takilma noktasi ve dogrulama olcumu pozu AMCL ye verilsin mi')
        self._declare('odom_hold_in_follow', False,
                      'Normal suruste patinajda teker hizini tut (yanlis alarm konumu bozar)')
        self._declare('loc_min_match', 0.25, 'Durgun kontrolde konum dogru sayilan tarama uyumu')
        self._declare('loc_check_timeout_s', 3.0,
                      'Robotun durmasi ve AMCL guncellemesi icin en uzun bekleme [s]')
        self._declare('loc_stationary_linear', 0.01, 'Durmus sayilan teker ileri hizi [m/s]')
        self._declare('loc_stationary_angular', 0.01, 'Durmus sayilan teker donme hizi [rad/s]')
        self._declare('max_relocalizations', 3, 'Bir hedef icin en fazla yeniden konumlanma')
        self._declare('max_relocalize_turns', 4, 'Bir yeniden konumlanmada en fazla donus adimi')
        self._declare('relocalize_timeout_s', 120.0, 'Yeniden konumlanma en uzun sure [s]')
        self._declare('relocalize_xy_range_m', 0.5, 'Yerel arama konum penceresi, her yana [m]')
        self._declare('relocalize_yaw_range_deg', 20.0, 'Yerel arama aci penceresi, her yana')
        self._declare('relocalize_min_gain', 0.1, 'Bulunan poz uyumu bu kadar artirmali')
        self._declare('relocalize_back_range_m', 6.0,
                      'Yakin arama yetmezse yon boyunca geriye aranan mesafe [m]; 0 kapali')
        self._declare('relocalize_forward_range_m', 0.0, 'Geri aramada ileriye de bakilan [m]')
        self._declare('relocalize_back_step_m', 0.1, 'Geri aramanin konum adimi [m]')
        self._declare('relocalize_xy_std', 0.1, 'Bulunan pozun xy belirsizligi [m]')
        self._declare('relocalize_yaw_std', 0.05, 'Bulunan pozun yaw belirsizligi [rad]')
        self._declare('keepout_exit_enabled', True, 'Yasak bolge dibindeyken duz cikisla planla')
        self._declare('keepout_exit_trigger_m', 0.38, 'Merkez yasak hucreye bundan yakinsa [m]')
        self._declare('keepout_exit_clearance_m', 0.45, 'Cikis noktasi yasak bolge payi [m]')
        self._declare('keepout_exit_wall_m', 0.40, 'Cikis noktasi duvar payi [m]')
        self._declare('keepout_exit_corridor_m', 0.30, 'Cikis parcasi duvar payi [m]')
        self._declare('keepout_exit_max_m', 2.0, 'Cikis noktasi en buyuk uzaklik [m]')
        self._declare('pose_buffer_period_s', 0.5, 'Suruste poz kayit araligi [s]')
        self._declare('pose_buffer_size', 10, 'Saklanan son poz sayisi')
        self._declare('anchor_xy_range_m', 0.3, 'Takilma noktasi aramasi, her pozun cevresi [m]')
        self._declare('anchor_yaw_range_deg', 15.0, 'Takilma noktasi aci penceresi')
        self._declare('anchor_min_gain', 0.05, 'Bulunan poz uyumu bu kadar artirmali')
        self._declare('verify_xy_range_m', 1.0, 'Kurtulma dogrulama aramasi, her yana [m]')
        self._declare('verify_yaw_range_deg', 20.0, 'Kurtulma dogrulama aci penceresi')
        self._declare('verify_min_match', 0.5, 'Dogrulamada konum dogru sayilan uyum')
        self._declare('escape_min_distance_m', 0.25,
                      'Takilma noktasindan kurtulmus sayilan uzaklik [m]')
        self._declare('reverse_clearance_m', 0.6, 'Geri gidis icin arkada bos harita [m]')
        self._declare('reverse_warning_s', 2.0, 'Geri gidisten once buzzer suresi [s]')
        self._declare('keepout_mask_topic', '/keepout_filter_mask', 'Yasak bolge maskesi')
        self._declare('rock_lookahead_m', 1.0, 'R4 yonu icin yol ileri bakisi [m]')
        self._declare('rock_max_heading_offset', 0.6, 'R4 en buyuk yon duzeltmesi [rad]')
        self._declare('check_settle_s', 0.5, 'Denetimden once robot dururken bekleme [s]')
        self._declare('arrival_check_enabled', True, 'Hedefte konum dogrulugu denetimi')
        self._declare('arrival_min_match', 0.6, 'Hedefte istenen en az tarama uyumu')
        self._declare('arrival_replan_shift_m', 0.15, 'Poz bundan fazla kayarsa yeniden sur [m]')
        self._declare('max_arrival_checks', 3, 'Bir hedefte en fazla varis denetimi')
        self._declare('map_frame', 'map', 'Harita cercevesi')
        self._declare('dodge_after_s', 8.0,
                      'Engel bu kadar kalkmazsa dolasma yolu istenir [s]; 0 dolasma kapali')
        self._declare('max_detours', 3, 'Bir hedef icin en fazla dolasma')
        self._declare('detour_max_ratio', 3.0, 'Dolasma yolu kalan yolun en fazla bu kati')
        self._declare('detour_max_extra_m', 15.0, 'Dolasma yolunun kalan yola en fazla eki [m]')
        self._declare('detour_planner_node', '/detour/detour_planner', 'Dolasma planlayicisi')
        self._declare('detour_clear_service',
                      '/detour/global_costmap/clear_entirely_global_costmap',
                      'Dolasma costmap temizleme servisi')
        self._declare('detour_action', '/detour/compute_path_to_pose', 'Dolasma yol istegi')
        self._declare('detour_settle_s', 1.0, 'Etkinlesince tarama isleme beklemesi [s]')
        self._declare('detour_timeout_s', 15.0, 'Bir dolasma isteginin en uzun suresi [s]')
        self._declare('detour_min_progress_m', 0.3,
                      'Dolasmadan sonra bu kadar ilerlenmediyse donus kurtarmasi yapilir [m]')
        self._declare('nomotion_update_service', '/request_nomotion_update',
                      'AMCL hareketsiz guncelleme servisi')
        self._declare('lifecycle_poll_s', 2.0, 'Lifecycle yoneticisi sorgu araligi [s]')
        self._declare('navigation_group', 'navigation', 'Navigasyon surec grubu')
        self._declare('localization_group', 'localization', 'EKF surec grubu')
        self._declare('navigation_lifecycle_manager', 'lifecycle_manager_navigation',
                      'Poz gelince baslatilan yonetici; bos ise manager baslatmaz')
        self._declare('localization_lifecycle_manager', 'lifecycle_manager_localization',
                      'AMCL ve map_server yoneticisi')
        self._declare('startup_retry_s', 5.0, 'Basarisiz navigasyon acilisindan sonra bekleme [s]')
        self._declare('startup_nomotion_s', 2.0,
                      'Poz verildi, AMCL yayinlamadiysa durgun guncelleme oncesi bekleme [s]')
        self._declare('pose_file', '~/.ros/agv_manager/last_pose.json', 'Son AMCL pozu dosyasi')
        self._declare('pose_save_period_s', 2.0, 'Poz kayit araligi [s]')
        self._declare('map_id', 'deneme_4_temiz', 'Yayinlanmis harita paketinin kimligi')
        self._declare('map_switch_mode', 'reset',
                      'Harita degisimi: reset (surecler kalir, Nav2 sifirlanir) ya da restart')
        self._declare('map_state_file', '~/.ros/agv_manager/last_map',
                      'Son secilen harita; acilista map_id yerine gecer, bos = kapali')
        self._declare('maps_root', '~/agv_ws/maps/nav', 'Harita paketlerinin koku')
        self._declare('pose_restore_max_age_s', 864000.0, 'Kayitli pozun en fazla yasi [s]')
        self._declare('pose_restore_min_match', 0.2,
                      'Kayitli pozda tarama noktalarinin haritaya oturmasi gereken en kucuk oran')
        self._declare('pose_match_tolerance_m', 0.10, 'Noktanin dolu hucreye uzakligi [m]')
        self._declare('map_topic', '/map', 'Harita konusu (transient_local)')
        self._declare('scan_topic', '/scan', 'Lidar taramasi')
        self._declare('pose_restore_xy_std', 0.2, 'Geri yuklenen poz xy belirsizligi [m]')
        self._declare('pose_restore_yaw_std', 0.15, 'Geri yuklenen poz yaw belirsizligi [rad]')
        self._declare('initial_pose_topic', '/initialpose', 'AMCL baslangic pozu konusu')
        self._declare('goal_topic', '/goal_pose', 'Hedef konusu (RViz 2D Goal Pose)')
        self._declare('elevator_goal_topic', '/agv_manager/elevator_goal', 'Asansor hedefi')
        self._declare('teleop_topic', '/cmd_vel_teleop', 'Kol komutu konusu')
        self._declare('monitor_state_topic', '/agv_collision_monitor/state', 'MonitorState')
        self._declare('motion_health_topic', '/motion_health', 'MotionHealth')
        self._declare('amcl_pose_topic', '/amcl_pose', 'AMCL pozu')
        self._declare('state_topic', '/agv_manager/state', 'ManagerState (transient_local)')
        self._declare('light_topic', '/plc/light', 'plc_driver isik konusu')
        self._declare('recovery_history_file', '~/.ros/agv_manager/recovery_history.json',
                      'Son 3 kurtarmanin kalici dosyasi')
        self._declare('recovery_test_mode', False,
                      'Takilma ya da kose kilidinde manevra yerine gorevi beklet')
        self._declare('recovery_trial_file', '~/.ros/agv_manager/recovery_trials.jsonl',
                      'Operator kurtarma denemelerinin olcum kaydi')
        self._declare('trial_odom_topic', '/odometry/filtered',
                      'Kurtarma denemesinde yer degistirmenin olculdugu odometri')
        self._declare('manual_recovery_timeout_s', 30.0,
                      'run_recovery eylemlerinin varsayilan zaman asimi [s]')
        self._declare('max_gate_exits', 2, 'Bir hedefte en fazla gecit cikis kurtarmasi')
        self._declare('gate_route_enabled', True,
                      'Gecit zonlarina gore hedefi giris, gecit manevrasi ve hedef olarak boler')
        self._declare('gate_entry_tolerance_m', 0.25,
                      'Robot girise bu kadar yakinsa planlamadan gecit manevrasi baslar [m]')
        self._declare('gate_entry_heading_rad', 0.35,
                      'Dogrudan gecit manevrasi icin en buyuk yon hatasi [rad]')
        self._declare('elevator_action', '/agv_elevator/ride', 'Asansor yurutucusu action adi')
        self._declare('elevator_group', 'elevator', 'Yurutucunun surec grubu')
        self._declare('elevator_start_wait_s', 20.0,
                      'Istege bagli yurutucunun hazir olmasi icin en uzun bekleme [s]')
        self._declare('elevator_linger_s', 5.0,
                      'Gorev bitince istege bagli yurutucu bu kadar sonra kapatilir [s]')
        self._declare('elevator_settle_s', 0.3,
                      'Nav2 -> yurutucu devrinde robotun duruyor sayilmasi icin sure [s]')
        self._declare('elevator_still_linear_mps', 0.02, 'Duruyor sayilan dogrusal hiz [m/s]')
        self._declare('elevator_still_angular_rad_s', 0.05, 'Duruyor sayilan donus hizi [rad/s]')
        self._declare('elevator_profile_wait_s', 3.0,
                      'Monitorun RECOVERY profilini bildirmesi icin azami sure [s]')
        self._declare('elevator_map_wait_s', 90.0,
                      'Kat degisiminde harita ve ilk poz icin azami sure [s]')
        self._declare('elevator_loc_settle_s', 1.0,
                      'Cikistan sonra konum dogrulamadan once bekleme [s]')
        self._declare('elevator_plc_wait_s', 5.0,
                      'PLC pivot modu onayi icin azami sure; asilirsa uyarip devam eder [s]')
        self._declare('field_mode_enabled', True,
                      'Hokuyo alan modunu yonet; false ise PLC modu hic yazilmaz (normal kalir)')
        self._declare('field_mode_topic', '/agv_manager/field_mode', 'Alan modu ve hiz tavani')
        self._declare('plc_field_mode_topic', '/plc/field_mode', 'plc_driver alan modu istegi')
        self._declare('plc_field_state_topic', '/plc/field_mode_state',
                      'plc_driver onayli alan modu durumu')
        self._declare('field_normal_speed', 0.40, 'Normal mod dogrusal hiz tavani [m/s]')
        self._declare('field_wide_speed', 0.60, 'Genis mod dogrusal hiz tavani [m/s]')
        self._declare('field_wide_enabled', True, 'Hizli bolgede genis mod kullanilsin mi')
        self._declare('field_pivot_linear_max', 0.05,
                      'Pivot modu bu dogrusal hizin altinda acilir [m/s]')
        self._declare('field_pivot_release_s', 1.0,
                      'Pivot istegi bitince pivot modu bu kadar korunur [s]')
        self._declare('field_pivot_max_s', 30.0, 'Pivot modunun en uzun suresi [s]')
        self._declare('field_speed_tolerance', 0.03,
                      'Alan kuculmeden once hizin normal tavan ustundeki payi [m/s]')
        self._declare('field_wide_enter_speed', 0.30, 'Genis moda giris dogrusal hizi [m/s]')
        self._declare('field_wide_exit_speed', 0.25, 'Genis moddan cikis dogrusal hizi [m/s]')
        self._declare('field_wide_enter_omega', 0.10, 'Genis moda giriste en buyuk donus [rad/s]')
        self._declare('field_wide_exit_omega', 0.20, 'Genis moddan cikis donus hizi [rad/s]')
        self._declare('field_wide_enter_delay_s', 1.0, 'Genis moda giris icin kesintisiz sure [s]')
        self._declare('field_wide_approach_speed', 0.0,
                      'Hizli bolgede duz surus: normal alan tavani [m/s]; 0 = kapali')
        self._declare('field_refresh_s', 1.0, 'Pivot istegini PLC surucusune yenileme araligi [s]')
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
            self._declare(f'{name}.required_nodes', [EMPTY], 'ROS grafindaki dugumler')
            self._declare(f'{name}.health_topics', [EMPTY], 'Taze kalmasi gereken konular')
            self._declare(f'{name}.health_timeout_s', 2.0, 'Konu bayatlama suresi [s]')
            self._declare(f'{name}.lifecycle_managers', [EMPTY], 'Aktif yoneticiler')
            self._declare(f'{name}.startup_grace_s', 30.0, 'Acilis icin taninan sure [s]')
            self._declare(f'{name}.unhealthy_grace_s', 2.0, 'Calisirken bozuk kalma suresi [s]')
            self._declare(f'{name}.max_restarts', 3, 'Ust uste yeniden baslatma siniri')
            self._declare(f'{name}.restart_backoff_s', 3.0, 'Yeniden baslatma beklemesi [s]')
            self._declare(f'{name}.auto_restart', True, 'Bozulunca yeniden baslatilsin mi')
            self._declare(f'{name}.on_demand', False, 'Yalniz gerektiginde acilsin mi')
            self.group_rules[name] = {
                key: [item for item in self._value(f'{name}.{key}') if item != EMPTY]
                for key in ('required_nodes', 'health_topics', 'lifecycle_managers')}
            self.group_rules[name]['timeout_s'] = self._value(f'{name}.health_timeout_s')
            configs.append(GroupConfig(
                name=name,
                command=expand_command(self._value(f'{name}.command'), self._substitutions()),
                startup_grace_s=self._value(f'{name}.startup_grace_s'),
                unhealthy_grace_s=self._value(f'{name}.unhealthy_grace_s'),
                max_restarts=self._value(f'{name}.max_restarts'),
                restart_backoff_s=self._value(f'{name}.restart_backoff_s'),
                auto_restart=self._value(f'{name}.auto_restart'),
                on_demand=self._value(f'{name}.on_demand')))
        return configs

    # ---------------------------------------------------------------- arayuzler

    def _create_interfaces(self) -> None:
        """Abonelikleri, yayinlari, action ve servis uclarini olusturur."""
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(ManagerState, self._value('state_topic'), latched)
        self.light_pub = self.create_publisher(String, self._value('light_topic'), 10)
        self.odom_hold_pub = self.create_publisher(Bool, self._value('odom_hold_topic'), 10)
        self.field_pub = self.create_publisher(
            FieldModeMsg, self._value('field_mode_topic'), latched)
        self.plc_field_pub = self.create_publisher(String, self._value('plc_field_mode_topic'), 10)
        self.create_subscription(
            String, self._value('plc_field_state_topic'), self.on_plc_field_state, latched)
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
        self.create_service(Trigger, '~/cancel', self.on_cancel)
        self.create_service(SetBool, '~/hold', self.on_hold)
        self.local_clear_client = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.create_service(SetBool, '~/recovery_test_mode', self.on_recovery_test_mode)
        self.create_service(Trigger, '~/reload_map', self.on_reload_map)
        self.create_service(SetMap, '~/set_map', self.on_set_map)
        self.create_service(GoToAddress, '~/go_to_address', self.on_go_to_address)
        self.address_pub = self.create_publisher(AddressList, '~/addresses', latched)
        self.all_address_pub = self.create_publisher(AddressList, '~/all_addresses', latched)
        self.active_path_pub = self.create_publisher(Path, '~/active_path', latched)
        self.navigate_server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', execute_callback=self.execute_navigate,
            goal_callback=self.on_navigate_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, self._value('map_topic'), self.on_map, map_qos)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, self._value('initial_pose_topic'), 10)
        self.map_switch = MapSwitch(self)
        self.wheel_odom_topic = self._value('motor_odom_topic')
        self.topic_subscriptions[self.wheel_odom_topic] = self.create_subscription(
            Odometry, self.wheel_odom_topic, self.on_wheel_odom, qos_profile_sensor_data)
        self.nomotion_client = self.create_client(Empty, self._value('nomotion_update_service'))
        watched = {manager for rules in self.group_rules.values()
                   for manager in rules['lifecycle_managers']}
        watched |= {self._value('localization_lifecycle_manager')}
        for manager in watched:
            self.manager_clients[manager] = self.create_client(Trigger, f'/{manager}/is_active')
        self.manage_client = None
        if self._value('navigation_lifecycle_manager'):
            self.manage_client = self.create_client(
                ManageLifecycleNodes,
                f'/{self._value("navigation_lifecycle_manager")}/manage_nodes')

    # ---------------------------------------------------------------- girdiler

    def on_teleop(self, _: Twist) -> None:
        """Kol komutunun geldigi ani saklar; udp_teleop yalniz silahliyken yayinlar."""
        self.last_teleop_s = time.monotonic()

    def on_monitor_state(self, message: MonitorState) -> None:
        """Monitorun son durumunu saklar.

        Args:
            message: Monitor durumu.
        """
        self.monitor_message = message
        self.monitor_state = message.state
        self.pivot_requested = message.pivot_requested
        self.monitor_seen_s = time.monotonic()

    def on_plc_field_state(self, message: String) -> None:
        """plc_driver'in onayli alan modu durumunu saklar.

        Args:
            message: normal, wide, pivot, switching ya da fault:<neden>.
        """
        self.plc_field_state = message.data

    def on_motion_health(self, message: MotionHealth) -> None:
        """Takilma sinifini saklar.

        Args:
            message: Hareket sagligi.
        """
        self.stuck_class = message.classification
        self.stuck_seen_s = time.monotonic()
        self.health = HealthSample(
            message.classification, message.r_stall, message.r_yaw, message.r_slip,
            message.v_ref_valid, self.wheel_twist[0])
        self._check_pivot_slip(message.r_yaw)
        if self.task.is_active or self.operator.is_busy:
            self.health_log.write((
                f'{time.time():.3f}', self.task.state.name, message.classification,
                f'{message.r_stall:.3f}', f'{message.r_yaw:.3f}', f'{message.r_slip:.3f}',
                f'{message.g_stall:.3f}', f'{message.g_yaw:.3f}', f'{message.g_slip:.3f}',
                int(message.v_ref_valid), f'{self.wheel_twist[0]:.3f}',
                f'{self.wheel_twist[1]:.3f}'))

    def _check_pivot_slip(self, r_yaw: float) -> None:
        """Yerinde donuste (surus ya da donus kurtarmasi) teker patinajini goreve bildirir.

        Args:
            r_yaw: Teker - jiroskop donme hizi farki [rad/s] (motion_health).
        """
        is_turning_task = self.task.state is TaskState.FOLLOW or (
            self.task.state is TaskState.RECOVER
            and int(self.task.recover_reason) == Recover.Goal.REASON_BOXED_IN)
        if not is_turning_task:
            self.pivot_slip.reset()
            return
        linear, angular = self.wheel_twist
        if not self.pivot_slip.step(time.monotonic(), linear, angular, angular - r_yaw):
            return
        text = (f'yerinde donus patinaji: tekerler {math.degrees(self.pivot_slip.wheel_rad):.0f}, '
                f'jiroskop {math.degrees(self.pivot_slip.gyro_rad):.0f} derece (son pencere)')
        self.get_logger().warning(text)
        self.operator.decide('recovery', text)
        if self._value('stuck_action_enabled'):
            self.confirmed_stuck_class = CLASS_SLIP_BOTH
            self.dispatch(Event.PIVOT_SLIP)

    def on_amcl_pose(self, message: PoseWithCovarianceStamped) -> None:
        """Poz kovaryansindan lokalizasyonun oturup oturmadigini cikarir; oturmus pozu kaydeder.

        Args:
            message: AMCL pozu.
        """
        if self.map_switch.is_busy:
            return  # eski haritanin parcaciklari
        self.amcl_pose_seen = True
        if self._is_navigation_awake():
            self.is_pose_restore_blocked = False
        self.last_amcl_message = message
        position = message.pose.pose.position
        self.in_fast_zone = is_in_any_polygon(position.x, position.y, self.fast_polygons)
        self.in_gate_zone = is_in_any_polygon(position.x, position.y, self.gate_polygons)
        self.task.in_gate_zone = self.in_gate_zone
        if self.loc_check is not None:
            self.loc_check[2] = True
        covariance = message.pose.covariance
        xy_limit = self._value('settle_max_xy_variance')
        self.is_localized = (
            covariance[COVARIANCE_X] < xy_limit and covariance[COVARIANCE_Y] < xy_limit
            and covariance[COVARIANCE_YAW] < self._value('settle_max_yaw_variance'))
        now_s = time.monotonic()
        if now_s - self.last_pose_save_s < self._value('pose_save_period_s'):
            return
        self._save_pose(message, now_s)

    def _save_pose(self, message: PoseWithCovarianceStamped, now_s: float) -> None:
        """Oturmus AMCL pozunu katin kaydina yazar; oturmamissa yazmaz.

        Args:
            message: AMCL pozu.
            now_s: Tekduze saat [s].
        """
        # Kapanmakta olan AMCL'nin pozu yeni haritanin katina yazilmasin.
        if not self.is_localized or not self.map_key or not self._is_navigation_awake():
            return
        self.last_pose_save_s = now_s
        pose = message.pose.pose
        try:
            save_pose(self.pose_file, self.floor, SavedPose(
                self.map_key, pose.position.x, pose.position.y, yaw_of(pose.orientation),
                time.time()), self._value('pose_restore_max_age_s'))
        except OSError as error:
            self.get_logger().warning(f'poz kaydedilemedi: {error}', throttle_duration_sec=60.0)

    def on_wheel_odom(self, message: Odometry) -> None:
        """Teker hizini saklar (durgunluk kontrolu) ve konunun tazeligini isaretler.

        Args:
            message: Surucunun odometrisi.
        """
        self.topic_seen_s[self.wheel_odom_topic] = time.monotonic()
        twist = message.twist.twist
        self.wheel_twist = (twist.linear.x, twist.angular.z)

    def on_scan(self, message: LaserScan) -> None:
        """Son taramayi saklar (yalniz gerektiginde abone olunur).

        Args:
            message: Lidar taramasi.
        """
        self.last_scan = message
        self.last_scan_s = time.monotonic()

    def on_goal_pose(self, message: PoseStamped) -> None:
        """Hedefi normal surus profiliyle baslatir.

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

    def on_cancel(self, _: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """Operator iptali: suren ya da askidaki gorevi birakir.

        Args:
            _: Bos istek.
            response: Doldurulacak cevap.

        Returns:
            Cevap.
        """
        was_elevator = self.elevator.task.is_active
        response.success = (self.task.is_active or was_elevator
                            or self.missions.mission.is_active)
        self.missions.cancel_from_operator()
        if was_elevator:
            self.elevator.cancel()
        elif response.success:
            self.dispatch(Event.CANCEL)
        response.message = 'gorev iptal edildi' if response.success else 'suren gorev yok'
        return response

    def on_hold(self, request: SetBool.Request,
                response: SetBool.Response) -> SetBool.Response:
        """Gorevi bekletir ya da bekletmeyi kaldirir (kaldirinca konum kontroluyle surer).

        Args:
            request: True beklet, False devam et.
            response: Doldurulacak cevap.

        Returns:
            Cevap.
        """
        if request.data:
            response.success = self.task.is_active
            if response.success:
                self.dispatch(Event.HOLD)
            response.message = ('gorev bekletiliyor' if response.success else
                                'suren gorev yok (kurtarma gorevsiz de calistirilabilir)')
        elif not self.task.is_held:
            response.success, response.message = False, 'bekletilen gorev yok'
        elif self.operator.is_busy:
            response.success = False
            response.message = f'once suren eylem bitmeli: {self.operator.action_name}'
        else:
            # Elle kurtarmadan sonra robot yer degistirmis olabilir: once konum kontrolu.
            self.is_manually_suspended = True
            self.dispatch(Event.RELEASE)
            response.success, response.message = True, 'gorev surdurulecek'
        return response

    def on_recovery_test_mode(self, request: SetBool.Request,
                              response: SetBool.Response) -> SetBool.Response:
        """Kurtarma testini acar ya da kapatir: acikken takilinca manevra yerine bekletilir.

        Args:
            request: True acik.
            response: Doldurulacak cevap.

        Returns:
            Cevap.
        """
        self.task.config.hold_on_stuck = request.data
        text = f'kurtarma testi {"acik: takilinca beklet" if request.data else "kapali"}'
        self.operator.decide('recovery', text)
        response.success, response.message = True, text
        return response

    # ---------------------------------------------------------------- gorev

    def start_goal(self, pose: PoseStamped, controller_id: str, goal_checker_id: str,
                   from_elevator: bool = False) -> bool:
        """Yeni hedefi kabul eder ve gorev makinesini baslatir.

        Args:
            pose: Hedef poz (map).
            controller_id: Yerel planlayici profili.
            goal_checker_id: Hedef denetleyici.
            from_elevator: Asansor gorevinin kendi Nav2 segmenti mi.

        Returns:
            Hedef kabul edildiyse True; sistem otonom surmeye uygun degilse False.
        """
        if self.elevator.task.is_active and not from_elevator:
            self.get_logger().warning('hedef reddedildi: asansor gorevi suruyor')
            return False
        if self.map_switch.is_busy:
            self.get_logger().warning('hedef reddedildi: harita degisiyor')
            return False
        if self.system.mode in BLOCKING_MODES:
            self.get_logger().warning(f'hedef reddedildi: mod {self.system.mode.name}')
            return False
        if self.operator.is_busy:
            self.get_logger().warning(
                f'hedef reddedildi: operator eylemi suruyor ({self.operator.action_name})')
            return False
        if (self._value('goal_check_enabled') and not from_elevator
                and controller_id == self._value('controller_id') and self.matcher is not None):
            x_m, y_m = pose.pose.position.x, pose.pose.position.y
            if (not self.matcher.can_stand_at(x_m, y_m)
                    or self.recovery_flow.goal_in_keepout(
                        x_m, y_m, self._value('goal_keepout_radius_m'))):
                text = (f'hedef reddedildi: x={x_m:.2f} y={y_m:.2f} duvara cok yakin, bos alanda '
                        'degil ya da yasak bolgede')
                self.get_logger().warning(text)
                self.operator.decide('task', text)
                return False
        self.controller_id, self.goal_checker_id = controller_id, goal_checker_id
        self.goal, self.target_goal, self.gate_route = pose, pose, None
        self.recovery_flow.poses.clear()
        self.dispatch(Event.GOAL)
        return True

    def _prepare_segment(self) -> bool:
        """Her plan isteginden once gecit rotasini gunceller; planlama yapilacaksa True doner.

        Robot bir gecit bolgesindeyse once kontrollu cikis kurtarmasi yapilir (gecit icinde
        planlama anlamsizdir). Aksi halde asil hedef bir gecidin odasindaysa (ya da robot odadaysa)
        planlama giris ucuna yapilir, ya da robot zaten giristeyse dogrudan gecit manevrasi baslar.
        Gecit sonrasi, cikis sonrasi ve her yeniden planda bu karar yeniden verilir.

        Returns:
            Planlama yapilacaksa True; gorev makinesine baska olay verildiyse False.
        """
        target = self.target_goal
        if target is None or self.controller_id != self._value('controller_id'):
            return True
        if self._value('gate_route_enabled') and self.in_gate_zone:
            self.operator.decide('task', 'robot gecit bolgesinde: once cikis')
            self.dispatch(Event.GATE_EXIT_NEEDED)
            return False
        crossing = self._plan_gate_crossing(target, self.controller_id)
        self.gate_route = crossing
        if crossing is None:
            self.goal = target
            self.task.gate_pending = False
            return True
        self.goal = self._entry_goal(crossing, target)
        direction = 'giris' if crossing.is_entering else 'cikis'
        self.operator.decide('task', f'gecit rotasi: {crossing.name} ({direction})')
        if self._is_at_gate_entry(crossing):
            self.dispatch(Event.GATE_START)
            return False
        self.task.gate_pending = True
        return True

    def _plan_gate_crossing(self, pose: PoseStamped, controller_id: str) -> Optional[GateCrossing]:
        """Hedef bir gecidin odasindaysa (ya da robot odadaysa) gerekli gecisi secer.

        Asansor profili ve poz bilinmiyorsa gecit kullanilmaz.

        Args:
            pose: Asil hedef.
            controller_id: Yerel planlayici profili.

        Returns:
            Gecis; gerekmiyorsa None.
        """
        amcl = self.last_amcl_message
        if (not self._value('gate_route_enabled') or self.bundle is None or not self.bundle.gates
                or amcl is None or controller_id != self._value('controller_id')):
            return None
        start = amcl.pose.pose.position
        return plan_crossing((start.x, start.y), (pose.pose.position.x, pose.pose.position.y),
                             self.bundle.gates)

    def _entry_goal(self, crossing: GateCrossing, template: PoseStamped) -> PoseStamped:
        """Gecit giris ucunu, yonu cikisa bakan hedef pozu olarak uretir.

        Args:
            crossing: Secilen gecis.
            template: Asil hedef (cerceve ve zaman damgasi buradan).

        Returns:
            Giris pozu.
        """
        entry = PoseStamped()
        entry.header = template.header
        entry.pose.position.x, entry.pose.position.y = crossing.entry[0], crossing.entry[1]
        entry.pose.orientation.z = math.sin(crossing.entry[2] / 2.0)
        entry.pose.orientation.w = math.cos(crossing.entry[2] / 2.0)
        return entry

    def _is_at_gate_entry(self, crossing: GateCrossing) -> bool:
        """Robot gecit girisinde ve eksene hizali mi (planlamadan manevra baslayabilir).

        Args:
            crossing: Secilen gecis.

        Returns:
            Giris toleransi ve yon toleransi icindeyse True.
        """
        pose = self.last_amcl_message.pose.pose
        distance = math.hypot(
            pose.position.x - crossing.entry[0], pose.position.y - crossing.entry[1])
        yaw_error = math.atan2(math.sin(crossing.entry[2] - yaw_of(pose.orientation)),
                               math.cos(crossing.entry[2] - yaw_of(pose.orientation)))
        return (distance < self._value('gate_entry_tolerance_m')
                and abs(yaw_error) < self._value('gate_entry_heading_rad'))

    def start_gate(self) -> None:
        """agv_recovery'den gecit manevrasi ister (giris ucundan cikis ucuna duz gecis)."""
        route = self.gate_route
        if route is None or not self.recover_client.server_is_ready():
            self.get_logger().error('gecit manevrasi baslatilamadi: rota ya da agv_recovery yok')
            self.dispatch(Event.GATE_FAILED)
            return
        goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_PASS)
        goal.gate_from.x, goal.gate_from.y = route.entry[0], route.entry[1]
        goal.gate_to.x, goal.gate_to.y = route.exit_pose[0], route.exit_pose[1]
        sequence = self.sequence
        self.gate_handle = None
        self.recover_client.send_goal_async(goal).add_done_callback(
            lambda future: self._on_gate_accepted(future, sequence))

    def _on_gate_accepted(self, future: Future, sequence: int) -> None:
        """Kabul edilen gecit manevrasinin sonucunu bekler.

        Args:
            future: Hedef kabul cevabi.
            sequence: Istegin ait oldugu gorev sirasi.
        """
        handle = future.result()
        if not handle.accepted:
            if sequence == self.sequence:
                self.dispatch(Event.GATE_FAILED)
            return
        if sequence != self.sequence:
            handle.cancel_goal_async()
            return
        self.gate_handle = handle
        handle.get_result_async().add_done_callback(
            lambda result: self._on_gate_result(result, handle))

    def _on_gate_result(self, future: Future, handle) -> None:
        """Gecit sonucunu gorev makinesine bildirir; basarida hedef asil hedefe doner.

        Args:
            future: Action sonucu.
            handle: Sonucun ait oldugu hedef tutamaci.
        """
        if handle is not self.gate_handle:
            return
        self.gate_handle = None
        wrapped = future.result()
        self.operator.decide('task', f'gecit manevrasi: {wrapped.result.message}')
        if wrapped.status == GoalStatus.STATUS_SUCCEEDED and wrapped.result.freed:
            self.gate_route = None
            self.dispatch(Event.GATE_OK)
        else:
            self.dispatch(Event.GATE_FAILED)

    def cancel_gate(self) -> None:
        """Suren gecit manevrasini iptal eder."""
        if self.gate_handle is not None:
            self.gate_handle.cancel_goal_async()
            self.gate_handle = None

    def dispatch(self, event: Event) -> None:
        """Olayi gorev makinesine verir ve dondurdugu eylemleri uygular.

        Args:
            event: Olay.
        """
        before, before_message = self.task.state, self.task.message
        actions = self.task.handle(event, time.monotonic())
        # Ayni durumda yeni neden de karardir (kurtarma icinde son R4 gibi).
        if self.task.state is not before or self.task.message != before_message:
            self.get_logger().info(
                f'gorev: {before.name} -> {self.task.state.name} ({self.task.message})')
            self.operator.decide(
                'task', f'{before.name} -> {self.task.state.name}: {self.task.message}')
        if event in (Event.GOAL, Event.CANCEL, Event.SUSPEND, Event.GATE_START):
            self.sequence += 1
            self.cancel_localization_check()
            self.detour_start_xy = None
        appliers = {
            Action.REQUEST_PLAN: self.request_plan,
            Action.START_FOLLOW: self.start_follow,
            Action.CANCEL_FOLLOW: self.cancel_follow,
            Action.START_RECOVERY: self.start_recovery,
            Action.CANCEL_RECOVERY: self.cancel_recovery,
            Action.CHECK_ARRIVAL: self.check_arrival,
            Action.SET_PROFILE_NAV:
                lambda: self.set_profile(SetMonitorProfile.Request.PROFILE_NAV),
            Action.SET_PROFILE_RECOVERY:
                lambda: self.set_profile(SetMonitorProfile.Request.PROFILE_RECOVERY),
            Action.CALL_HELP: lambda: self.system.request_help(self.task.message),
            Action.CHECK_LOCALIZATION: lambda: self.start_localization_check(search=False),
            Action.REFINE_LOCALIZATION: lambda: self.start_localization_check(
                search=True, refine=True),
            Action.RELOCALIZE_SEARCH: lambda: self.start_localization_check(search=True),
            Action.REQUEST_DETOUR: self.request_detour,
            Action.START_GATE: self.start_gate,
            Action.CANCEL_GATE: self.cancel_gate,
        }
        for action in actions:
            appliers[action]()
        if self.task.state in (TaskState.NONE, TaskState.DONE, TaskState.FAILED):
            self.gate_route, self.target_goal = None, None

    def request_plan(self) -> None:
        """planner_server'dan hedefe yol ister; sunucu yoksa plan basarisiz sayilir."""
        if not self._prepare_segment():
            return
        if not self.plan_client.server_is_ready():
            self.get_logger().error('compute_path_to_pose sunucusu yok')
            self.dispatch(Event.PLAN_FAILED)
            return
        request = ComputePathToPose.Goal(
            goal=self.goal, planner_id=self._value('planner_id'), use_start=False)
        prefix = self.recovery_flow.keepout_exit(self.goal)
        if prefix:
            request.use_start, request.start = True, prefix[-1]
        sequence = self.sequence
        self.plan_client.send_goal_async(request).add_done_callback(
            lambda future: self._on_plan_accepted(future, sequence, prefix))

    def _on_plan_accepted(self, future: Future, sequence: int, prefix: list) -> None:
        """Plan istegi kabul edildiyse sonucunu bekler.

        Args:
            future: Hedef kabul cevabi.
            sequence: Istegin ait oldugu gorev sirasi.
            prefix: Yasak bolgeden cikis parcasi; yoksa bos.
        """
        handle = future.result()
        if sequence != self.sequence:
            return
        if not handle.accepted:
            self.dispatch(Event.PLAN_FAILED)
            return
        handle.get_result_async().add_done_callback(
            lambda result: self._on_plan_result(result, sequence, prefix))

    def _on_plan_result(self, future: Future, sequence: int, prefix: list) -> None:
        """Plan sonucunu gorev makinesine bildirir.

        Args:
            future: Action sonucu.
            sequence: Istegin ait oldugu gorev sirasi.
            prefix: Yasak bolgeden cikis parcasi; yola basa eklenir.
        """
        if sequence != self.sequence:
            return
        wrapped = future.result()
        if wrapped.status == GoalStatus.STATUS_SUCCEEDED and wrapped.result.path.poses:
            self.path = wrapped.result.path
            self.path.poses = prefix[:-1] + list(self.path.poses)
            self.dispatch(Event.PLAN_OK)
        else:
            self.dispatch(Event.PLAN_FAILED)

    def start_follow(self) -> None:
        """controller_server'a yolu secili profille izletir."""
        if not self.follow_client.server_is_ready():
            self.get_logger().error('follow_path sunucusu yok')
            self.dispatch(Event.FOLLOW_FAILED)
            return
        self.active_path_pub.publish(self.path)
        self.clear_local_costmap()
        request = FollowPath.Goal(
            path=self.path, controller_id=self.controller_id,
            goal_checker_id=self.goal_checker_id,
            progress_checker_id=self._value('progress_checker_id'))
        sequence = self.sequence
        self.follow_handle = None
        self.follow_client.send_goal_async(request).add_done_callback(
            lambda future: self._on_follow_accepted(future, sequence))

    def clear_local_costmap(self) -> None:
        """Local costmap'i temizler; keepout filtresi guncel pozla sonraki dongude yeniden yazar.

        Local costmap'te temizleyen katman yoktur: konum duzeltilince eski pozla yazilmis yasak
        hucreler kalir ve robot bos yerde tikali sayilir (saha 2026-11-25).
        """
        if self.local_clear_client.service_is_ready():
            self.local_clear_client.call_async(ClearEntireCostmap.Request())

    def _on_follow_accepted(self, future: Future, sequence: int) -> None:
        """Kabul edilen FollowPath tutamacini saklar; gorev degistiyse hemen iptal eder.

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
        """Gelen FollowPath sonucunu bildirir; kendi iptal ettigimiz hedefinki yok sayilir.

        Args:
            future: Action sonucu.
            handle: Sonucun ait oldugu hedef tutamaci.
        """
        if handle is not self.follow_handle:
            return
        self.follow_handle = None
        self._clear_active_path()
        wrapped = future.result()
        if wrapped.status == GoalStatus.STATUS_SUCCEEDED:
            self.dispatch(Event.FOLLOW_DONE)
            return
        error_msg = wrapped.result.error_msg
        self.get_logger().warning(
            f'follow_path basarisiz ({wrapped.result.error_code}): {error_msg}')
        # Jazzy controller_server error_msg'i doldurmuyor; agv_local_planner kose kilidini
        # ControllerTimedOut ile bildirir, burada sonuc kodundan taninir.
        is_boxed_in = (wrapped.result.error_code == FollowPath.Result.CONTROLLER_TIMED_OUT
                       or 'BOXED_IN' in error_msg)
        if is_boxed_in and self._value('boxed_in_recovery_enabled'):
            self.dispatch(Event.BOXED_IN)
        elif wrapped.result.error_code == FollowPath.Result.FAILED_TO_MAKE_PROGRESS:
            self._report_path_blocked()
            self.dispatch(Event.PATH_BLOCKED)
        else:
            self.dispatch(Event.FOLLOW_FAILED)

    def _report_path_blocked(self) -> None:
        """Tikanmayi (saglik durumu) harita pozuyla gunluge ve karar kaydina yazar."""
        text = 'saglik: yol tikali (controller ilerleyemiyor)'
        if self.last_amcl_message is not None:
            pose = self.last_amcl_message.pose.pose
            text += (f'; harita pozu x={pose.position.x:.2f} y={pose.position.y:.2f} '
                     f'yaw={yaw_of(pose.orientation):.2f}')
        self.get_logger().warning(text)
        self.operator.decide('recovery', text)

    def cancel_follow(self) -> None:
        """Suren FollowPath hedefini iptal eder."""
        if self.follow_handle is not None:
            self.follow_handle.cancel_goal_async()
            self.follow_handle = None
        self._clear_active_path()

    def _clear_active_path(self) -> None:
        """Izlenen yol kalmadiginda bos yol yayinlar; arayuzde eski yol kalmasin."""
        empty = Path()
        empty.header.frame_id = self._value('map_frame')
        empty.header.stamp = self.get_clock().now().to_msg()
        self.active_path_pub.publish(empty)

    def start_recovery(self) -> None:
        """agv_recovery'den takilma sinifina gore kurtarma manevrasi ister."""
        if not self.recover_client.server_is_ready():
            self.dispatch(Event.RECOVER_FAILED)
            return
        sequence = self.sequence
        self.recover_handle = None
        if int(self.task.recover_reason) == Recover.Goal.REASON_GATE_EXIT:
            goal = self.gate_exit_goal()
            if goal is None:
                self.get_logger().error('gecit cikisi planlanamadi: robot eksene hizali degil')
                self.dispatch(Event.RECOVER_FAILED)
                return
        else:
            goal = Recover.Goal(
                reason=int(self.task.recover_reason),
                classification=(CLASS_PATH_BLOCKED if self.task.is_path_blocked
                                else self.confirmed_stuck_class),
                allow_backtrack=not self.task.backtrack_used)
            if self.task.is_last_chance:
                goal.primitive = Recover.Result.PRIMITIVE_R4_ROCK
            if goal.reason == Recover.Goal.REASON_STUCK:
                goal.turn_direction = self.recovery_flow.freer_side()   # R6'nin uzun darbesi
            if self.task.config.turn_strike and goal.reason == Recover.Goal.REASON_BOXED_IN:
                goal.turn_direction = self.recovery_flow.freer_side()
                # Donus olmazsa merdiven patinaj sinifiyla (R4) calisir.
                self.confirmed_stuck_class = CLASS_SLIP_BOTH
            if goal.reason == Recover.Goal.REASON_STRAIGHT_STRIKE:
                goal.front_limit_m = float(self.recovery_flow.front_limit_m())
        reason = REASON_NAMES.get(
            int(self.task.recover_reason), str(int(self.task.recover_reason)))
        detail = reason_text(reason, self.task.is_path_blocked, self.task.is_last_chance)
        self.get_logger().info(detail)
        self.operator.record_recovery(reason, 'task', detail)
        is_ladder = goal.reason == Recover.Goal.REASON_STUCK
        is_reverse_exit = goal.reason == Recover.Goal.REASON_GATE_EXIT and goal.gate_reverse
        if not is_ladder and not is_reverse_exit:
            self._send_recovery(goal, sequence)
            return
        self.recovery_flow.prepare(goal, lambda ready: self._send_recovery(ready, sequence))

    def _send_recovery(self, goal: Recover.Goal, sequence: int) -> None:
        """Hazirlanan kurtarma hedefini gonderir; geri gidis yasaksa geri cikisi reddeder.

        Args:
            goal: Recover hedefi.
            sequence: Istegin ait oldugu gorev sirasi.
        """
        if sequence != self.sequence:
            return
        if goal.gate_reverse and not goal.allow_reverse:
            self.get_logger().error('gecit cikisi iptal: arkada yer yok')
            self.dispatch(Event.RECOVER_FAILED)
            return
        self.send_recover_goal(goal).add_done_callback(
            lambda future: self._on_recover_accepted(future, sequence))

    def send_recover_goal(self, goal: Recover.Goal) -> Future:
        """Kurtarma hedefini gonderir; basamaklar karar gunlugune yazilir.

        Args:
            goal: Recover hedefi.

        Returns:
            Hedef kabul cevabinin gelecegi.
        """
        self.narrator.reset()
        return self.recover_client.send_goal_async(
            goal, feedback_callback=self._on_recover_feedback)

    def _on_recover_feedback(self, message) -> None:
        """Yeni bir basamak ya da manevra baslayinca ne yapildigini ve sagligi yazar.

        Args:
            message: Recover geri bildirimi.
        """
        feedback = message.feedback
        text = self.narrator.step(
            feedback.primitive, list(feedback.ladder), feedback.last_step_lidar_m)
        if text:
            self._report_recovery(f'{text} | {health_text(self._fresh_health())}')

    def _fresh_health(self) -> Optional[HealthSample]:
        """Taze motion_health olcumunu dondurur; yoksa None."""
        age_s = time.monotonic() - self.stuck_seen_s
        return self.health if age_s < self._value('motion_health_timeout_s') else None

    def _report_recovery(self, text: str) -> None:
        """Kurtarma anlatimini gunluge ve karar kaydina yazar.

        Args:
            text: Aciklama.
        """
        self.get_logger().info(text)
        self.operator.decide('recovery', text)

    def gate_exit_goal(self) -> Optional[Recover.Goal]:
        """Robotun icinde bulundugu gecitten kontrollu cikis icin Recover hedefini uretir.

        Returns:
            Hedef; robot bir gecit bolgesinde degilse ya da eksene hizali degilse (pivotsuz cikis
            yok) None.
        """
        amcl = self.last_amcl_message
        if amcl is None or self.bundle is None:
            return None
        pose = amcl.pose.pose
        position = (pose.position.x, pose.position.y)
        gate = gate_containing(position, self.bundle.gates)
        if gate is None:
            return None
        plan = plan_exit((position[0], position[1], yaw_of(pose.orientation)), gate)
        if plan is None:
            return None
        goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_EXIT)
        goal.gate_from.x, goal.gate_from.y = plan.from_point
        goal.gate_to.x, goal.gate_to.y = plan.to_point
        goal.gate_reverse = plan.is_reverse
        return goal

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
            lambda result: self._on_recover_result(result, handle, sequence))

    def _on_recover_result(self, future: Future, handle, sequence: int) -> None:
        """Kurtarma sonucunu bildirir.

        Args:
            future: Action sonucu.
            handle: Sonucun ait oldugu hedef tutamaci.
            sequence: Istegin ait oldugu gorev sirasi.
        """
        # Iptal edilen (askiya alinan) kurtarmada da geri gidildiyse hedefin R2 hakki harcanmistir.
        if sequence == self.sequence and future.result().result.used_backtrack:
            self.task.backtrack_used = True
        if handle is not self.recover_handle:
            return
        self.recover_handle = None
        wrapped = future.result()
        freed = wrapped.status == GoalStatus.STATUS_SUCCEEDED and wrapped.result.freed
        is_ladder = (self.task.state is TaskState.RECOVER
                     and int(self.task.recover_reason) == Recover.Goal.REASON_STUCK)
        next_step = '; simdi haritada dogrulaniyor' if is_ladder else ''
        text = (f'manevra bitti: {wrapped.result.message} | '
                f'{health_text(self._fresh_health())}{next_step}')
        if not freed:
            text += f' | {self.describe_monitor()}'
        self._report_recovery(text)
        if is_ladder:
            # Merdivenin kendi olcumu yetmez: karar haritadaki dogrulamanindir.
            self.recovery_flow.verify(lambda escaped: self._on_escape_checked(escaped, sequence))
            return
        is_turn_step = self.task.state is TaskState.RELOCALIZE
        self.dispatch(Event.RECOVER_OK if freed else Event.RECOVER_FAILED)
        if not freed and not is_turn_step:
            self.schedule_post_recovery_check()

    def _on_escape_checked(self, escaped: bool, sequence: int) -> None:
        """Haritadaki kurtulma dogrulamasini goreve bildirir.

        Args:
            escaped: Robot takilma noktasindan uzaklasti mi.
            sequence: Istegin ait oldugu gorev sirasi.
        """
        if sequence != self.sequence:
            return
        self.dispatch(Event.RECOVER_OK if escaped else Event.RECOVER_FAILED)

    def check_arrival(self) -> None:
        """Hedefte konum dogrulugunu olcturur."""
        sequence = self.sequence
        self.recovery_flow.check_arrival(
            lambda ratio, shift_m: self._on_arrival_checked(ratio, shift_m, sequence))

    def _on_arrival_checked(self, ratio: Optional[float], shift_m: float,
                            sequence: int) -> None:
        """Varis olcumunu gorev olayina cevirir.

        Args:
            ratio: Tarama uyumu; olculemediyse None.
            shift_m: Pozun duzeltmeyle kaydigi uzaklik [m].
            sequence: Istegin ait oldugu gorev sirasi.
        """
        if sequence != self.sequence:
            return
        if ratio is None:
            self.get_logger().warning('hedefte konum olculemedi')
            self.dispatch(Event.ARRIVAL_OK)
        elif shift_m > self._value('arrival_replan_shift_m'):
            self.dispatch(Event.ARRIVAL_MOVED)
        elif ratio >= self._value('arrival_min_match'):
            self.dispatch(Event.ARRIVAL_OK)
        else:
            self.dispatch(Event.ARRIVAL_LOW)

    def describe_monitor(self) -> str:
        """Kurtarma basarisizliginin nedenini okumak icin monitorun son durumunu yazar.

        Returns:
            Durum, olcek ve (varsa) en yakin engel noktasi.
        """
        message = self.monitor_message
        if message is None:
            return 'monitor durumu yok'
        point = message.critical_point
        return (f'monitor durum {message.state}, engel noktasi (base_link) '
                f'x={point.x:.2f} y={point.y:.2f}')

    def cancel_recovery(self) -> None:
        """Suren kurtarma manevrasini, hazirligini ve dogrulamasini iptal eder."""
        self.recovery_flow.cancel()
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

    # ---------------------------------------------------------------- navigasyon acilisi

    def _substitutions(self) -> Dict[str, str]:
        """Grup komutlarinda $(map_id) ve $(maps_root) yerine konacak degerler.

        Returns:
            Ad -> deger.
        """
        return {'map_id': self._value('map_id'), 'maps_root': self._value('maps_root')}

    def _restore_last_map(self) -> None:
        """Son canli gecilen haritayi geri yukler; paket artik yoksa map_id parametresi kalir."""
        path = os.path.expanduser(self._value('map_state_file'))
        if not path or not os.path.isfile(path):
            return
        try:
            with open(path, encoding='utf-8') as handle:
                map_id = handle.read().strip()
            load_bundle(self._value('maps_root'), map_id)
        except (BundleError, OSError, KeyError, TypeError, ValueError) as error:
            self.get_logger().warning(f'son harita yuklenemedi: {error}')
            return
        self.set_parameters([Parameter('map_id', value=map_id)])
        self.get_logger().info(f'son harita: {map_id}')

    def _remember_map(self) -> None:
        """Etkin harita kimligini sonraki acilis icin yazar."""
        path = os.path.expanduser(self._value('map_state_file'))
        if not path:
            return
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w', encoding='utf-8') as handle:
                handle.write(self.bundle.map_id + '\n')
        except OSError as error:
            self.get_logger().warning(f'son harita yazilamadi: {error}')

    def _load_bundle(self) -> None:
        """Yayinlanmis harita paketini yukler; yuklenemezse bos tablolarla surer.

        Paket yoksa navigasyon grubu zaten acilamaz ve HELP verir; manager'in kendisi
        denetim yapmaya devam eder.
        """
        try:
            self.bundle = load_bundle(self._value('maps_root'), self._value('map_id'))
        except BundleError as error:
            self.bundle = None
            self.get_logger().error(f'harita paketi yuklenemedi: {error}')

    @property
    def map_key(self) -> str:
        """Kayitli pozun ait oldugu harita anahtari (harita kimligi ve paket ozeti)."""
        return self.bundle.map_key if self.bundle else ''

    @property
    def floor(self) -> str:
        """Etkin haritanin kati; paket yoksa 0."""
        return self.bundle.floor if self.bundle else '0'

    def _publish_addresses(self) -> None:
        """Etkin haritanin ve butun katlarin adres tablosunu yayinlar."""
        # Bina modeli yalniz burada (acilis ve harita degisimi) yeniden kurulur.
        self.building = load_building_model(self._value('maps_root'))
        for error in self.building.errors:
            self.get_logger().error(f'bina ayari: {error}')
        message = AddressList()
        message.header.stamp = self.get_clock().now().to_msg()
        if self.bundle is not None:
            message.map_id, message.floor = self.bundle.map_id, self.bundle.floor
            # Terminal isareti building.yaml'dadir; etkin paket yayinli degilse yoktur.
            known = self.building.floors.get(self.bundle.floor)
            source = (known if known is not None and known.map_id == self.bundle.map_id
                      else self.bundle)
            message.addresses = [self._address_message(item) for item in source.addresses]
        self.address_pub.publish(message)
        message.addresses = [self._address_message(item) for item in self.building.addresses()]
        self.all_address_pub.publish(message)

    def _address_message(self, item) -> Address:
        """Adres kaydini mesaja cevirir.

        Args:
            item: map_bundle.Address.

        Returns:
            Mesaj.
        """
        message = Address(id=item.address_id, name=item.name, room=item.room,
                          map_id=item.map_id, floor=item.floor, terminal=item.terminal)
        message.pose = self._address_pose(item)
        return message

    def _address_pose(self, item) -> PoseStamped:
        """Adresin varis pozunu map cercevesinde uretir.

        Args:
            item: map_bundle.Address.

        Returns:
            Poz.
        """
        pose = PoseStamped()
        pose.header.frame_id = self._value('map_frame')
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = item.x_m, item.y_m
        pose.pose.orientation.z = math.sin(item.yaw_rad / 2.0)
        pose.pose.orientation.w = math.cos(item.yaw_rad / 2.0)
        return pose

    def on_go_to_address(self, request: GoToAddress.Request,
                         response: GoToAddress.Response) -> GoToAddress.Response:
        """Adresi cozer ve normal surus profiliyle hedef olarak baslatir.

        Args:
            request: Adres (kimlik, genel kimlik ya da oda numarasi).
            response: Doldurulacak cevap.

        Returns:
            Cevap.
        """
        address = find_address(self.bundle.addresses, request.address) if self.bundle else None
        if address is None:
            other = self.building.find_address(request.address, self.floor)
            if other is None:
                response.message = f'adres bulunamadi: {request.address}'
                return response
            response.resolved_id = other.global_id
            response.message = self.elevator.start_trip(other)
            response.accepted = not response.message.startswith('reddedildi')
            return response
        response.resolved_id = address.global_id
        response.accepted = self.start_goal(
            self._address_pose(address), self._value('controller_id'),
            self._value('goal_checker_id'))
        reason = ('harita degisiyor' if self.map_switch.is_busy
                  else f'mod {self.system.mode.name}')
        response.message = ('hedef baslatildi' if response.accepted
                            else f'hedef reddedildi: {reason}')
        return response

    def on_reload_map(self, _: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """Harita paketini yeniden okur; ozet degistiyse navigasyon gruplarini yeniden acar.

        Yalniz IDLE iken kabul edilir: gorev ya da kurtarma suruyorken harita degismez.

        Args:
            _: Bos istek.
            response: Doldurulacak cevap.

        Returns:
            Cevap.
        """
        if (self.system.mode is not Mode.IDLE or self.task.is_active
                or self.map_switch.is_busy):
            response.message = f'harita yuklenemez: mod {self.system.mode.name}'
            return response
        previous, previous_bundle = self.map_key, self.bundle
        self._load_bundle()
        self._apply_zones()
        self._publish_addresses()
        response.success = self.bundle is not None
        if not response.success:
            response.message = 'harita paketi yuklenemedi, ayrinti manager gunlugunde'
        elif self.map_key == previous:
            response.message = f'harita ayni ({self.map_key}); adres tablosu yenilendi'
        else:
            # Robot yerinde duruyor: oturmus pozu yeni icerikte de ilk poz olur.
            pose = self._amcl_pose() if self.is_localized else None
            self._switch_bundle(self.bundle, pose, previous_bundle)
            response.message = f'harita yuklendi: {self.map_key}'
        return response

    def on_set_map(self, request: SetMap.Request,
                   response: SetMap.Response) -> SetMap.Response:
        """Baska bir harita paketine gecer (kat degisimi); ilk poz operatorden beklenir.

        Gorev, asansor gorevi ya da kurtarma eylemi surerken ve motor gucu kesikken reddedilir.
        BOOT, MANUAL ve HELP modlarinda kabul edilir: yanlis secilen harita, ilk poz
        beklenirken de duzeltilebilmelidir. Paket yuklenemezse eski harita surer.

        Args:
            request: Paket kimligi.
            response: Doldurulacak cevap.

        Returns:
            Cevap.
        """
        refusal = self._set_map_refusal(request.map_id)
        if refusal:
            response.message = f'harita degistirilmedi: {refusal}'
            return response
        try:
            bundle = load_bundle(self._value('maps_root'), request.map_id)
        except (BundleError, OSError, KeyError, TypeError, ValueError) as error:
            response.message = f'harita degistirilmedi: paket yuklenemedi: {error}'
            return response
        self._switch_bundle(bundle, None, self.bundle)
        response.success = True
        response.message = (f'harita {bundle.map_id} (kat {bundle.floor}) yukleniyor; '
                            'ardindan 2D Pose Estimate ile ilk pozu verin')
        return response

    def _switch_bundle(self, bundle: MapBundle, pose: Optional[tuple],
                       previous: Optional[MapBundle]) -> None:
        """Yuklenmis pakete gecer: Nav2 aciksa sifirlayarak, degilse surecleri yeniden baslatarak.

        Args:
            bundle: Yeni harita paketi.
            pose: Yeni haritada verilecek ilk poz (x, y, yaw); None ise operatorden beklenir.
            previous: Navigasyonun su an yuklu paketi.
        """
        is_live = self.map_switch.can_switch(previous, bundle)
        self.map_switch.cancel()
        self.set_parameters([Parameter('map_id', value=bundle.map_id)])
        self.bundle = bundle
        self.arrival_pose = (None if pose is None
                             else SavedPose(bundle.map_yaml, *pose, time.time()))
        self._forget_map_state()
        self._apply_zones()
        self._publish_addresses()
        for name in self.supervisor.names:
            self.supervisor.set_command(name, expand_command(
                self._value(f'{name}.command'), self._substitutions()))
        self._remember_map()
        if is_live:
            self.map_switch.start(bundle)
        else:
            self._restart_navigation_groups()
        self.operator.decide('map', f'harita degistirildi: {self.map_key}, kat {self.floor}')

    def _amcl_pose(self) -> Optional[tuple]:
        """Son AMCL pozunu (x, y, yaw) verir; yoksa None."""
        if self.last_amcl_message is None:
            return None
        pose = self.last_amcl_message.pose.pose
        return pose.position.x, pose.position.y, yaw_of(pose.orientation)

    def on_floor_arrival(self, request: ElevatorCommand.Request) -> str:
        """Elle kat gecisi: kabindeki robot icin hedef katin haritasina ve ilk pozuna gecer.

        Args:
            request: Asansor ve varilan kat.

        Returns:
            Cevap metni; 'reddedildi' ile baslarsa gecis yapilmamistir.
        """
        pose = self._amcl_pose()
        try:
            map_id, arrival = plan_arrival(self.building, self.floor, request.elevator_id,
                                           request.target_floor, pose)
        except ValueError as error:
            return f'reddedildi: {error}'
        refusal = self._set_map_refusal(map_id)
        if refusal:
            return f'reddedildi: {refusal}'
        bundle = self.building.floors[request.target_floor]
        self._switch_bundle(bundle, arrival, self.bundle)
        return (f'kat {bundle.floor} haritasi yukleniyor; ilk poz hazir olunca verilecek '
                f'(x={arrival[0]:.2f}, y={arrival[1]:.2f})')

    def switch_floor(self, elevator_id: str, target_floor: str, pose: Optional[tuple]) -> str:
        """Asansor gorevi icin hedef katin haritasina gecer (gorev suruyorken de calisir).

        Args:
            elevator_id: Binilen asansor.
            target_floor: Inilen kat.
            pose: Robotun kaynak kattaki AMCL pozu (x, y, yaw); None ya da kabindan uzaksa
                kabin noktasi kullanilir.

        Returns:
            Hata metni; basariliysa bos.
        """
        if self.map_switch.is_busy:
            return 'onceki harita degisimi suruyor'
        try:
            _, arrival = plan_arrival(self.building, self.floor, elevator_id, target_floor, pose)
        except ValueError as error:
            return str(error)
        self._switch_bundle(self.building.floors[target_floor], arrival, self.bundle)
        return ''

    def measure_match(self) -> Optional[tuple]:
        """Son taramanin AMCL pozundaki uyumunu verir.

        Returns:
            (uyum orani, poz haritada durulabilir mi); olculemiyorsa None.
        """
        measurement = self._measure_match()
        if measurement is None:
            return None
        ratio, _, estimate = measurement
        return ratio, self.matcher.can_stand_at(*estimate[:2])

    def loc_min_match(self) -> float:
        """Konum dogru sayilan en az uyum orani."""
        return self._loc_min_match()

    def _set_map_refusal(self, map_id: str) -> str:
        """Haritanin su an degistirilememe nedenini verir.

        Args:
            map_id: Istenen paket kimligi.

        Returns:
            Neden; degistirilebiliyorsa bos.
        """
        if not map_id or os.path.basename(map_id) != map_id or map_id.startswith('.'):
            return f'gecersiz harita kimligi: {map_id!r}'
        if self.map_switch.is_busy:
            return 'onceki harita degisimi suruyor'
        if self.task.is_active or self.elevator.task.is_active or self.operator.is_busy:
            return 'gorev, asansor gorevi ya da kurtarma eylemi suruyor; once bitirin ya da iptal'
        if self.motor.is_lost:
            return 'motor gucu kesik'
        return ''

    def _forget_map_state(self) -> None:
        """Onceki haritaya ait poz, eslestirici, hedef ve yol bilgisini siler."""
        self.is_pose_restore_blocked = True
        self.matcher = None
        self.last_amcl_message = None
        self.amcl_pose_seen = False
        self.is_localized = False
        self.is_pose_searched = False
        self.searched_pose = None
        self.loc_check = None
        self.post_check_due_s = None
        self.in_fast_zone = self.in_gate_zone = False
        self.task.in_gate_zone = False
        self.goal = self.target_goal = self.path = self.gate_route = None
        self.startup.reset()
        self.recovery_flow.reset_map()
        empty_path = Path()
        empty_path.header.frame_id = self._value('map_frame')
        self.active_path_pub.publish(empty_path)

    def _apply_zones(self) -> None:
        """Etkin paketin gecit ve hizli bolge cokgenlerini alir."""
        self.gate_polygons = [gate.polygon for gate in self.bundle.gates] if self.bundle else []
        self.fast_polygons = [zone.polygon for zone in self.bundle.fast_zones] \
            if self.bundle else []

    def _is_navigation_awake(self) -> bool:
        """Navigasyon grubu kapatilmakta ya da uyutulmus degil mi."""
        group = self._value('navigation_group')
        return (group not in self.group_rules
                or self.supervisor.state(group) is not GroupState.SLEEPING)

    def _restart_navigation_groups(self) -> None:
        """Navigasyon ve dolasma gruplarini kapatip yeniden acar; poz yeniden beklenir."""
        names = [name for name in (self._value('navigation_group'), 'detour')
                 if name in self.group_rules]
        for name in names:
            self.supervisor.sleep(name)
        for name in reversed(names):
            self.supervisor.wake(name)

    def _step_navigation_startup(self, now_s: float) -> None:
        """Lokalizasyon ve AMCL pozu hazirsa navigasyon lifecycle yoneticisini baslatir.

        Args:
            now_s: Tekduze saat [s].
        """
        group = self._value('navigation_group')
        if self.manage_client is None or group not in self.group_rules:
            return
        state = self.supervisor.state(group)
        if state is GroupState.STARTING and self.navigation_group_state is not GroupState.STARTING:
            # Grup yeniden acildi: AMCL yeni, eski poz gecersiz.
            self.startup.reset()
            self.amcl_pose_seen = False
            self.is_pose_searched = False
            self.searched_pose = None
        self.navigation_group_state = state
        if state not in (GroupState.STARTING, GroupState.RUNNING):
            return
        if not self.manage_client.service_is_ready():
            return
        localization_group = self._value('localization_group')
        ekf_running = (localization_group not in self.group_rules
                       or self.supervisor.state(localization_group) is GroupState.RUNNING)
        saved = None
        restorable, note = False, ''
        if not self.amcl_pose_seen and self.arrival_pose is not None:
            saved, restorable = self.arrival_pose, True
        elif not self.amcl_pose_seen and self.is_pose_restore_blocked:
            note = 'harita degisti: ilk pozu arayuzden verin'
        elif not self.amcl_pose_seen:
            saved = load_pose(self.pose_file, self.floor)
            restorable, note = self._check_saved_pose(saved)
            if restorable and self.searched_pose is not None:
                saved = self.searched_pose
            if note and note != self.last_pose_note:
                # Uyum orani taramadan taramaya oynar; mesaj her adimda yinelenmesin.
                self.get_logger().warning(
                    f'kayitli poz kullanilmiyor: {note}', throttle_duration_sec=10.0)
            self.last_pose_note = note
        if self.map_switch.is_busy:
            return  # AMCL sifirlaniyor; verilen poz kaybolur ve yayin hakki bosa harcanir
        action = self.startup.step(now_s, StartupInputs(
            localization_ready=ekf_running and self._is_manager_active(
                self._value('localization_lifecycle_manager'), now_s),
            pose_seen=self.amcl_pose_seen,
            saved_pose_available=restorable,
            pose_note=note,
            navigation_active=self._is_manager_active(
                self._value('navigation_lifecycle_manager'), now_s)))
        if action is StartupAction.PUBLISH_POSE:
            self._publish_saved_pose(saved, now_s)
        elif (not self.amcl_pose_seen and self.startup.pose_publishes > 0
              and now_s - self.startup.last_pose_publish_s >= self._value('startup_nomotion_s')
              and now_s - self.last_startup_nomotion_s >= self._value('startup_nomotion_s')
              and self.nomotion_client.service_is_ready()):
            # Durgun robotta AMCL verilen pozu yayinlamaz; navigasyon pozu bekleyip takilir.
            self.last_startup_nomotion_s = now_s
            self.nomotion_client.call_async(Empty.Request())
        elif action in (StartupAction.STARTUP, StartupAction.RESUME):
            command = (ManageLifecycleNodes.Request.STARTUP if action is StartupAction.STARTUP
                       else ManageLifecycleNodes.Request.RESUME)
            # Yeni haritada poz oturdu; kat gecisi pozu bir daha verilmez.
            self.arrival_pose = None
            self.get_logger().info(f'navigasyon yoneticisi: {action.name}')
            self.manage_client.call_async(ManageLifecycleNodes.Request(command=command)) \
                .add_done_callback(self._on_manage_result)

    def on_map(self, message: OccupancyGrid) -> None:
        """Haritayi kayitli poz denetimi icin hazirlar.

        Args:
            message: map_server haritasi.
        """
        info = message.info
        self.matcher = OccupancyMatcher(
            message.data, info.width, info.height, info.resolution, info.origin.position.x,
            info.origin.position.y, self._value('pose_match_tolerance_m'),
            self._value('relocalize_wall_clearance_m'))

    def _check_saved_pose(self, saved: Optional[SavedPose]) -> tuple:
        """Kayitli pozun yasina, haritasina ve taramanin haritaya uyumuna bakar.

        Args:
            saved: Katin kayitli pozu (None olabilir).

        Returns:
            (kullanilabilir mi, kullanilamiyorsa nedeni).
        """
        floor = self.floor
        if saved is None:
            return False, f'{floor}. kat icin kayit yok'
        if not is_restorable(saved, self.map_key, time.time(),
                             self._value('pose_restore_max_age_s')):
            return False, 'kayit eski ya da baska haritaya ait'
        if self.matcher is None or self.last_scan is None:
            return False, 'harita ya da tarama bekleniyor'
        scan = self.last_scan
        points = scan_points_in_base(scan.ranges, scan.angle_min, scan.angle_increment,
                                     scan.range_min, scan.range_max, self.lidar_mount)
        ratio = self.matcher.match_ratio(points, saved.x_m, saved.y_m, saved.yaw_rad)
        minimum = self._value('pose_restore_min_match')
        if ratio < minimum and not self._search_saved_pose(saved, points):
            return False, (f'tarama kayitli poza uymuyor (uyum %{ratio * 100:.0f}, '
                           f'gereken %{minimum * 100:.0f})')
        return True, ''

    def _search_saved_pose(self, saved: SavedPose, points) -> bool:
        """Kayitli poz oturmuyorsa cevresinde acilis basina bir kez poz arar.

        Args:
            saved: Katin kayitli pozu.
            points: (N, 2) tarama noktalari base_link cercevesinde [m].

        Returns:
            Uyumu loc_min_match'i gecen bir poz bulunduysa True (searched_pose'da).
        """
        if not self.is_pose_searched:
            self.is_pose_searched = True
            best = search_best_pose(self.matcher, points, saved.x_m, saved.y_m, saved.yaw_rad,
                                    self.search_window)
            rules = self._search_rules()
            distance_m = math.hypot(best.x_m - saved.x_m, best.y_m - saved.y_m)
            if best.ratio >= required_match(distance_m, rules.min_match, rules.jump_m,
                                            rules.jump_min_match):
                self.searched_pose = SavedPose(
                    saved.map_file, best.x_m, best.y_m, best.yaw_rad, saved.stamp_s)
            self.get_logger().warning(
                f'kayitli poz cevresinde arama: uyum %{best.ratio * 100:.0f}'
                + ('; bulunan poz verilecek' if self.searched_pose else '; yetersiz'))
        return self.searched_pose is not None

    def _on_manage_result(self, future: Future) -> None:
        """manage_nodes cevabini acilis sirasina bildirir.

        Args:
            future: Servis cevabi.
        """
        success = future.result() is not None and future.result().success
        if not success:
            self.get_logger().warning('navigasyon acilisi basarisiz; tekrar denenecek')
        self.startup.on_call_result(time.monotonic(), success)

    def _publish_saved_pose(self, saved: SavedPose, now_s: float) -> None:
        """Kayitli pozu AMCL'ye baslangic pozu olarak verir.

        Args:
            saved: Kayitli poz.
            now_s: Tekduze saat [s].
        """
        self._publish_initial_pose(saved.x_m, saved.y_m, saved.yaw_rad,
                                   self._value('pose_restore_xy_std'),
                                   self._value('pose_restore_yaw_std'))
        if saved is self.arrival_pose:
            self.get_logger().info(
                f'harita degisimi: ilk poz verildi (x={saved.x_m:.2f}, y={saved.y_m:.2f})')
            return
        age_s = time.time() - saved.stamp_s
        self.get_logger().warning(
            f'kayitli poz geri yuklendi (x={saved.x_m:.2f}, y={saved.y_m:.2f}, '
            f'yaw={math.degrees(saved.yaw_rad):.0f} derece, {age_s:.0f} s once); '
            "RViz'de dogrulayin")

    def relocalize_near(self, x_m: float, y_m: float, yaw_rad: float) -> Optional[float]:
        """Beklenen poz cevresinde taramayi haritaya oturtur ve bulunan pozu AMCL'ye verir.

        Kabinden cikista kullanilir: kabinde AMCL bozulur, robotun asansor onunde oldugu
        bilinir. Robot kabine bakiyor da olabilir (geri cikis), ters yon de aranir; belirgin
        ustun degilse beklenen yon secilir.

        Args:
            x_m: Beklenen x [m] (map).
            y_m: Beklenen y [m] (map).
            yaw_rad: Beklenen yon [rad] (map).

        Returns:
            Bulunan pozun uyum orani; harita ya da tarama yoksa None.
        """
        if self.matcher is None or self.last_scan is None:
            return None
        scan = self.last_scan
        points = scan_points_in_base(scan.ranges, scan.angle_min, scan.angle_increment,
                                     scan.range_min, scan.range_max, self.lidar_mount)
        window = SearchWindow(xy_range_m=0.8, yaw_range_rad=math.radians(40.0))
        best = search_best_pose(self.matcher, points, x_m, y_m, yaw_rad, window)
        reverse = search_best_pose(self.matcher, points, x_m, y_m, yaw_rad + math.pi, window)
        if reverse.ratio > best.ratio + 0.10:
            best = reverse
        self.get_logger().info(
            f'kabin sonrasi poz aramasi: uyum %{best.ratio * 100:.0f} '
            f'(x={best.x_m:.2f}, y={best.y_m:.2f}, yaw={math.degrees(best.yaw_rad):.0f})')
        if best.ratio >= self._value('verify_min_match'):
            self._publish_initial_pose(best.x_m, best.y_m, best.yaw_rad,
                                       self._value('pose_restore_xy_std'),
                                       self._value('pose_restore_yaw_std'))
        else:
            # Arama tutmazsa AMCL kabindeki bozuk pozda kalmaz: beklenen poz genis payla verilir.
            self._publish_initial_pose(x_m, y_m, yaw_rad, self._value('pose_restore_xy_std'),
                                       self._value('pose_restore_yaw_std'))
        return best.ratio

    def _publish_initial_pose(self, x_m: float, y_m: float, yaw_rad: float, xy_std_m: float,
                              yaw_std_rad: float) -> None:
        """Verilen pozu AMCL'ye /initialpose olarak yayinlar.

        Args:
            x_m: Poz x [m] (map).
            y_m: Poz y [m] (map).
            yaw_rad: Poz yonu [rad] (map).
            xy_std_m: xy belirsizligi [m].
            yaw_std_rad: Yaw belirsizligi [rad].
        """
        message = PoseWithCovarianceStamped()
        message.header.frame_id = self._value('map_frame')
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = x_m
        message.pose.pose.position.y = y_m
        message.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
        covariance = [0.0] * 36
        covariance[COVARIANCE_X] = covariance[COVARIANCE_Y] = xy_std_m ** 2
        covariance[COVARIANCE_YAW] = yaw_std_rad ** 2
        message.pose.covariance = covariance
        self.initial_pose_pub.publish(message)

    # ---------------------------------------------------------------- dolasma ve konum kontrolu

    def request_detour(self) -> None:
        """Dolasma planlayicisindan yol ister; asansor profilinde ya da planlayici yoksa vazgecer.

        Planlayici yoksa ya da mesgulse DETOUR_FAILED verilir; gorev beklemeye devam eder.
        """
        if self._is_detour_stuck() and self._value('boxed_in_recovery_enabled'):
            self.get_logger().warning('dolasma yolunda ilerlenemedi: donus kurtarmasi')
            self.detour_start_xy = None
            self.dispatch(Event.BOXED_IN)
            return
        is_elevator = self.controller_id == self._value('elevator_controller_id')
        if (self.detour is None or is_elevator
                or not self.detour.request(self.goal, time.monotonic())):
            self.get_logger().info('dolasma yapilmiyor (asansor profili ya da planlayici yok)')
            self.dispatch(Event.DETOUR_FAILED)
            return
        self.detour_sequence = self.sequence
        self.get_logger().warning('engel kalkmadi: dolasma yolu isteniyor')

    def _step_detour(self, now_s: float) -> None:
        """Dolasma isteginin sonucunu alir; yol makulse goreve verir.

        Args:
            now_s: Tekduze saat [s].
        """
        if self.detour is None:
            return
        self.detour.step(now_s)
        result = self.detour.take_result()
        if result is None:
            return
        if self.detour_sequence != self.sequence or self.task.state is not TaskState.BLOCKED:
            return
        if result is False:
            self.get_logger().warning('dolasma yolu bulunamadi; bekleniyor')
            self.dispatch(Event.DETOUR_FAILED)
            return
        detour_m = path_length_m([(p.pose.position.x, p.pose.position.y) for p in result.poses])
        remaining_m = self._remaining_path_m()
        if not is_detour_acceptable(detour_m, remaining_m, self._value('detour_max_ratio'),
                                    self._value('detour_max_extra_m')):
            self.get_logger().warning(
                f'dolasma yolu cok uzun ({detour_m:.1f} m, kalan {remaining_m:.1f} m); bekleniyor')
            self.dispatch(Event.DETOUR_FAILED)
            return
        self.get_logger().warning(f'dolasma yolu: {detour_m:.1f} m (kalan {remaining_m:.1f} m)')
        self.path = result
        self.detour_start_xy = self._robot_xy()
        self.dispatch(Event.DETOUR_OK)

    def _robot_xy(self) -> Optional[tuple]:
        """Son AMCL pozunun (x, y)'sini dondurur; yoksa None.

        Returns:
            (x [m], y [m]) ya da None.
        """
        if self.last_amcl_message is None:
            return None
        position = self.last_amcl_message.pose.pose.position
        return position.x, position.y

    def _is_detour_stuck(self) -> bool:
        """Onceki dolasma kabul edildikten sonra robot detour_min_progress_m ilerlemedi mi.

        Returns:
            Ilerlemediyse True; bu hedefte dolasma yoksa False.
        """
        here = self._robot_xy()
        if self.detour_start_xy is None or here is None:
            return False
        return math.dist(here, self.detour_start_xy) < self._value('detour_min_progress_m')

    def _remaining_path_m(self) -> float:
        """Izlenen yolda robottan hedefe kalan uzunlugu dondurur (son AMCL pozuna gore).

        Returns:
            Kalan uzunluk [m]; yol yoksa 0.
        """
        if self.path is None:
            return 0.0
        points = [(p.pose.position.x, p.pose.position.y) for p in self.path.poses]
        if self.last_amcl_message is None:
            return path_length_m(points)
        position = self.last_amcl_message.pose.pose.position
        return remaining_length_m(points, position.x, position.y)

    def start_localization_check(self, search: bool, refine: bool = False) -> None:
        """Durgun konum kontrolunu baslatir: AMCL'den hareketsiz guncelleme istenir.

        Olcum robot durunca, AMCL yeni poz yayinlayinca ve yeni tarama gelince on_tick'te yapilir.

        Args:
            search: Tarama oturmuyorsa yerel izgara aramasi yapilsin mi.
            refine: Uyum yeterliyken de yakinda daha iyi poz aransin mi (manevra sonrasi).
        """
        self.cancel_localization_check()
        self.loc_check = [time.monotonic(), search, False, refine and search]
        if self.nomotion_client.service_is_ready():
            self.nomotion_client.call_async(Empty.Request())

    def cancel_localization_check(self) -> None:
        """Bekleyen konum kontrolunu ve suren aramayi birakir."""
        self.loc_check = None
        self.search_job.cancel()

    def _step_localization_check(self, now_s: float) -> None:
        """Bekleyen kontrol hazirsa (ya da sure dolduysa) olcer ve sonucu goreve bildirir.

        Args:
            now_s: Tekduze saat [s].
        """
        if self.search_job.is_pending:
            self._finish_search()
            return
        if self.loc_check is None:
            return
        started_s, search, is_amcl_updated, refine = self.loc_check
        linear, angular = self.wheel_twist
        is_stationary = (abs(linear) < self._value('loc_stationary_linear')
                         and abs(angular) < self._value('loc_stationary_angular'))
        is_ready = is_amcl_updated and is_stationary and self.last_scan_s > started_s
        if not is_ready and now_s - started_s < self._value('loc_check_timeout_s'):
            return
        self.loc_check = None
        measurement = self._measure_match() if is_ready else None
        if measurement is None:
            # Olculemedi (harita, tarama, AMCL ya da durgunluk yok): kanit yokken gorev
            # durdurulmaz.
            if self.task.is_strike_check:
                self.get_logger().error('konum kontrolu yapilamadi: sert donus surdurulmuyor')
                self.dispatch(Event.LOC_LOST)
                return
            self.get_logger().warning('konum kontrolu yapilamadi; yeniden plana geciliyor')
            self.dispatch(Event.LOC_OK)
            return
        ratio, _, estimate = measurement
        is_good = (ratio >= self._loc_min_match()
                   and self.matcher.can_stand_at(*estimate[:2]))
        if refine if is_good else search:
            self._start_search(measurement)
            return
        self._report_match(ratio, estimate)

    def _report_match(self, ratio: float, estimate: tuple) -> None:
        """Olculen uyuma gore goreve konum dogru ya da kayip bilgisini verir.

        Args:
            ratio: Tahmin pozunda tarama uyumu.
            estimate: Tahmin pozu (x, y, yaw).
        """
        is_possible = self.matcher.can_stand_at(*estimate[:2])
        if is_possible and ratio >= self._loc_min_match():
            self.get_logger().info(f'konum kontrolu: uyum %{ratio * 100:.0f}, dogru')
            self.operator.decide('recovery', f'konum kontrolu: uyum %{ratio * 100:.0f}, dogru')
            self.dispatch(Event.LOC_OK)
            return
        text = f'konum kontrolu: uyum %{ratio * 100:.0f}, kayip'
        if not is_possible:
            text += (f' (poz x={estimate[0]:.2f} y={estimate[1]:.2f} duvarin icinde, dibinde '
                     'ya da haritanin bos alaninda degil)')
        self.get_logger().warning(text)
        self.operator.decide('recovery', text)
        self.dispatch(Event.LOC_LOST)

    def _measure_match(self) -> Optional[tuple]:
        """Son taramanin son AMCL pozunda haritaya uyumunu olcer (robot dururken).

        Returns:
            (oran, base_link noktalari, (x, y, yaw)); harita, tarama ya da poz yoksa None.
        """
        if self.matcher is None or self.last_scan is None or self.last_amcl_message is None:
            return None
        pose = self.last_amcl_message.pose.pose
        estimate = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
        scan = self.last_scan
        points = scan_points_in_base(scan.ranges, scan.angle_min, scan.angle_increment,
                                     scan.range_min, scan.range_max, self.lidar_mount)
        return self.matcher.match_ratio(points, *estimate), points, estimate

    def _loc_min_match(self) -> float:
        """Konum dogru sayilan en az uyum; sert donus adimlari arasinda daha sikidir."""
        return self._value(
            'turn_strike_min_match' if self.task.is_strike_check else 'loc_min_match')

    def _search_rules(self) -> SearchRules:
        """Bulunan pozun kabul kosullarini parametrelerden okur."""
        return SearchRules(
            self._loc_min_match(), self._value('relocalize_jump_m'),
            self._value('relocalize_jump_min_match'), self._value('relocalize_min_gain'))

    def _start_search(self, measurement: tuple) -> None:
        """Tahmin cevresinde pozu arka planda aramaya baslar.

        Args:
            measurement: _measure_match ciktisi.
        """
        ratio, points, estimate = measurement
        is_wrong = (ratio < self._loc_min_match()
                    or not self.matcher.can_stand_at(*estimate[:2]))
        # Patinajda teker odometrisi ileri kacar: yakin cevrede bulunamazsa geride aranir.
        windows = [self.search_window]
        # Uyum zaten yeterliyken uzak geri arama yapilmaz: benzer bir yere atlayabilir.
        if self.back_window.back_range_m > 0.0 and is_wrong:
            windows.append(self.back_window)
        matcher, rules = self.matcher, self._search_rules()
        self.search_job.start(
            lambda: find_better_pose(matcher, points, estimate, ratio, windows, rules),
            (ratio, estimate))

    def _finish_search(self) -> None:
        """Arama bittiyse daha iyi pozu AMCL'ye verip yeniden olcer; yoksa sonucu bildirir."""
        done = self.search_job.take()
        if done is None:
            return
        found, error, (ratio, estimate) = done
        x_m, y_m, yaw_rad = estimate
        if error is not None:
            self.get_logger().error(f'yerel arama basarisiz: {error}')
            self._report_match(ratio, estimate)
            return
        best, is_better = found
        self.get_logger().warning(
            f'yerel arama: uyum %{ratio * 100:.0f} -> %{best.ratio * 100:.0f} '
            f'(dx={best.x_m - x_m:+.2f}, dy={best.y_m - y_m:+.2f}, '
            f'dyaw={math.degrees(best.yaw_rad - yaw_rad):+.0f} derece)'
            + ('; poz verildi' if is_better else '; poz degismedi'))
        if not is_better:
            self._report_match(ratio, estimate)
            return
        change = f'%{ratio * 100:.0f} -> %{best.ratio * 100:.0f}'
        self.operator.decide('recovery', f'konum duzeltildi: uyum {change}')
        self._publish_initial_pose(best.x_m, best.y_m, best.yaw_rad,
                                   self._value('relocalize_xy_std'),
                                   self._value('relocalize_yaw_std'))
        self.start_localization_check(search=False)

    def _update_scan_subscription(self) -> None:
        """Taramaya yalniz gerektiginde abone olur: acilista poz kontrolu ve durgun kontrol.

        Python'da 40 Hz tarama cozmek surekli CPU harcar; diger zamanlarda abonelik kapalidir.
        """
        is_needed = (not self.amcl_pose_seen or self.loc_check is not None
                     or self.recovery_flow.needs_scan or self.elevator.needs_scan)
        if is_needed and self.scan_subscription is None:
            self.scan_subscription = self.create_subscription(
                LaserScan, self._value('scan_topic'), self.on_scan, qos_profile_sensor_data)
        elif not is_needed and self.scan_subscription is not None:
            self.destroy_subscription(self.scan_subscription)
            self.scan_subscription = None
            self.last_scan = None

    def _is_manager_active(self, manager: str, now_s: float) -> bool:
        """Lifecycle yoneticisinin son sorguda aktif oldugunu dondurur.

        Args:
            manager: Yonetici adi.
            now_s: Tekduze saat [s].

        Returns:
            Aktif ve cevap taze ise True.
        """
        active, seen_s = self.manager_active.get(manager, (False, float('-inf')))
        return active and now_s - seen_s <= 3.0 * self._value('lifecycle_poll_s')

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
        # Motor gucu kesikken teker verisinin susmasi beklenen durumdur; surucu grubu yeniden
        # baslatilmaz, roboteq_driver kendi baglantisini saniyede bir yeniden dener.
        is_motor_silent = self.motor.is_lost and name == self._value('drive_group')
        for topic in rules['health_topics']:
            self._watch_topic(topic)
            if is_motor_silent and topic == self._value('motor_odom_topic'):
                continue
            if now_s - self.topic_seen_s.get(topic, float('-inf')) > rules['timeout_s']:
                problems.append(f'konu bayat: {topic}')
        for manager in rules['lifecycle_managers']:
            if not self._is_manager_active(manager, now_s):
                problems.append(f'aktif degil: {manager}')
        return GroupHealth(problems)

    # ---------------------------------------------------------------- dongu

    def on_tick(self) -> None:
        """Ana dongu: gruplari denetler, gorevi ilerletir, modu secer, durumu yayinlar."""
        now_s = time.monotonic()
        self._poll_lifecycle_managers(now_s)
        nodes = set(self.get_node_names())
        self._step_motor_power(now_s, nodes)
        self._update_scan_subscription()
        health = {name: self._group_health(name, now_s, nodes) for name in self.supervisor.names}
        for message in self.supervisor.tick(now_s, health):
            self.get_logger().warning(message)
            self.operator.decide('group', message)
        self.map_switch.tick(now_s)
        self._step_navigation_startup(now_s)
        self._feed_task_events(now_s)
        self.elevator.step(now_s)
        self.missions.step(now_s)
        mode = self.system.update(SystemInputs(
            all_groups_running=self.supervisor.all_running,
            any_group_failed=self.supervisor.any_failed,
            teleop_active=now_s - self.last_teleop_s < self._value('teleop_hold_s'),
            task_state=self.task.state,
            motor_power_lost=self.motor.is_lost,
            waking_up=self.motor.is_waking,
            task_held=self.task.is_held,
            elevator_active=self.elevator.task.is_elevator_mode))
        if mode is not self.last_mode:
            self.operator.decide(
                'mode', f"{self.last_mode.name if self.last_mode else '-'} -> {mode.name}"
                f"{': ' + self.system.help_reason if self.system.help_reason else ''}")
            self.last_mode = mode
        self._apply_mode_to_task(mode, now_s)
        self._finish_navigate_goal()
        self._publish_peripherals(mode, now_s)
        self._step_field_mode(mode, now_s)
        self._publish_state(mode)

    def _step_field_mode(self, mode: Mode, now_s: float) -> None:
        """Hokuyo alan modunu secer; yalniz degisince (pivotta 1 Hz yenileyerek) yayinlar.

        Args:
            mode: Bu adimin sistem modu.
            now_s: Tekduze saat [s].
        """
        if not self._value('field_mode_enabled'):
            return
        wants_wide = (self.in_fast_zone and self.task.state is TaskState.FOLLOW
                      and self.controller_id == self._value('controller_id'))
        decision = self.field.step(now_s, FieldInputs(
            plc_state=self.plc_field_state,
            pivot_requested=self.pivot_requested,
            force_pivot=(self.elevator.force_pivot
                         or self.elevator.task.is_in_elevator_area),
            wants_wide=wants_wide,
            linear_speed_mps=abs(self.wheel_twist[0]),
            is_navigating=(mode in (Mode.NAVIGATING, Mode.RECOVERING, Mode.ELEVATOR)
                           or self.operator.is_busy),
            angular_speed_rad_s=self.wheel_twist[1]))
        key = (decision.requested, decision.confirmed, round(decision.linear_cap_mps, 3),
               decision.reason)
        is_pivot = decision.requested is FieldMode.PIVOT
        refresh_due = is_pivot and now_s - self.last_field_publish_s >= self._value(
            'field_refresh_s')
        if key == self.last_field_key and not refresh_due:
            return
        if key != self.last_field_key:
            text = (f'alan modu: istenen {decision.requested.name}, onayli '
                    f'{decision.confirmed.name}, tavan {decision.linear_cap_mps:.2f} m/s '
                    f'({decision.reason}); hiz {self.wheel_twist[0]:.2f} m/s, '
                    f'donus {self.wheel_twist[1]:.2f} rad/s')
            self.get_logger().info(text)
            self.operator.decide('field_mode', text)
        self.last_field_key, self.last_field_publish_s = key, now_s
        self.plc_field_pub.publish(String(data=PLC_COMMAND_NAMES[decision.requested]))
        message = FieldModeMsg(
            requested=int(decision.requested), confirmed=int(decision.confirmed),
            linear_cap=float(decision.linear_cap_mps), reason=decision.reason)
        message.header.stamp = self.get_clock().now().to_msg()
        self.field_pub.publish(message)

    def _step_motor_power(self, now_s: float, nodes: set) -> None:
        """Motor gucunun kesilip geldigini izler; pozu kaydeder, gruplari uyutur ve uyandirir.

        Args:
            now_s: Tekduze saat [s].
            nodes: ROS grafindaki dugum adlari.
        """
        topic = self._value('motor_odom_topic')
        self._watch_topic(topic)
        event = self.motor.step(now_s, MotorInputs(
            driver_alive=self._value('motor_driver_node') in nodes,
            last_odom_s=self.topic_seen_s.get(topic, float('-inf')),
            groups_running=self.supervisor.all_running))
        if event is MotorEvent.NONE:
            return
        self.get_logger().warning(f'motor gucu: {event.value} ({self.motor.message})')
        sleep_groups = [name for name in self._value('motor_loss_sleep_groups')
                        if name in self.group_rules]
        if event is MotorEvent.LOST and self.last_amcl_message is not None:
            self._save_pose(self.last_amcl_message, now_s)
        elif event is MotorEvent.SLEEP:
            for name in sleep_groups:
                self.supervisor.sleep(name)
        elif event is MotorEvent.WAKE:
            for name in reversed(sleep_groups):
                self.supervisor.wake(name)

    def _apply_mode_to_task(self, mode: Mode, now_s: float) -> None:
        """Modu goreve yansitir: askiya al, iptal et ya da askidaki gorevi surdur.

        Args:
            mode: Bu adimda secilen sistem modu.
            now_s: Tekduze saat [s].
        """
        if not self.task.is_active:
            return
        policy = self.system.task_policy()
        if policy is TaskPolicy.SUSPEND:
            if self.task.state is not TaskState.SUSPENDED:
                self.get_logger().warning(f'gorev askiya alindi: mod {mode.name}')
                self.dispatch(Event.SUSPEND)
            if mode is Mode.MANUAL:
                self.is_manually_suspended = True
            # suspend_max_s yalniz kol icindir; e-stop ne kadar surerse sursun hedef korunur.
            if self.motor.is_lost or self.motor.is_waking:
                self.task.hold_suspension(now_s)
            return
        if policy is TaskPolicy.CANCEL:
            self.get_logger().warning(f'gorev iptal: mod {mode.name}')
            self.dispatch(Event.CANCEL)
            return
        if (self.task.state is TaskState.SUSPENDED and not self.task.is_held
                and self._can_resume(now_s)):
            # Kolla surulen robotun konumu devam etmeden once kontrol edilir.
            event = Event.RESUME_CHECK if self.is_manually_suspended else Event.RESUME
            self.is_manually_suspended = False
            self.dispatch(event)

    def _can_resume(self, now_s: float) -> bool:
        """Askidaki gorev surdurulebilir mi: kol sustu ve navigasyon hazir.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Surdurulebilirse True.
        """
        # Kol silahliyken udp_teleop sifir yayinlar; yalniz kol birakilinca (disarm ya da baglanti
        # kaybi) konu susar. Bekleme, operatorun hemen yeniden surmesine firsat verir.
        is_teleop_quiet = now_s - self.last_teleop_s >= self._value('manual_resume_delay_s')
        manager = self._value('navigation_lifecycle_manager')
        is_navigation_active = not manager or self._is_manager_active(manager, now_s)
        return is_teleop_quiet and is_navigation_active and self.plan_client.server_is_ready()

    def _feed_task_events(self, now_s: float) -> None:
        """Monitor, takilma ve lokalizasyon bilgisini gorev olaylarina cevirir.

        Ozel dugum yoksa (durumu bayatsa) ilgili dal devre disidir: monitor yoksa BLOCKED,
        motion_health yoksa STUCK olusmaz.

        Args:
            now_s: Tekduze saat [s].
        """
        self.task.config.recovery_available = self.recover_client.server_is_ready()
        self._step_localization_check(now_s)
        self.recovery_flow.step(now_s)
        self._record_pose(now_s)
        self._step_detour(now_s)
        monitor_fresh = now_s - self.monitor_seen_s < self._value('monitor_state_timeout_s')
        is_stopped = monitor_fresh and self.monitor_state == MonitorState.STATE_STOPPED
        if self.task.state is TaskState.FOLLOW and is_stopped:
            self.dispatch(Event.MONITOR_STOPPED)
        elif self.task.state is TaskState.BLOCKED and not is_stopped:
            self.dispatch(Event.MONITOR_CLEAR)
        health_fresh = now_s - self.stuck_seen_s < self._value('motion_health_timeout_s')
        is_stuck = health_fresh and self.stuck_class != 0
        sample = self.health if health_fresh else HealthSample()
        if is_stuck != self.was_stuck:
            self.was_stuck = is_stuck
            self.get_logger().warning(
                f'motion_health sinifi: {self.stuck_class if is_stuck else 0} '
                f'(gorev {self.task.state.name}) r_stall={sample.r_stall:.2f} '
                f'r_yaw={sample.r_yaw:.2f} r_slip={sample.r_slip:.2f}')
        if self.task.state is not TaskState.FOLLOW:
            self.stuck_confirmer.reset()
        else:
            self._confirm_stuck(now_s, sample)
        self._publish_odom_hold(sample)
        self._step_stationary_checks(now_s)
        if self.task.state is TaskState.SETTLE and self.is_localized:
            self.dispatch(Event.LOCALIZED)
        self.dispatch(Event.TICK)

    def _record_pose(self, now_s: float) -> None:
        """Surus sirasindaki pozu takilma noktasi aramasi icin saklar.

        Args:
            now_s: Tekduze saat [s].
        """
        if self.task.state is not TaskState.FOLLOW or self.last_amcl_message is None:
            return
        pose = self.last_amcl_message.pose.pose
        self.recovery_flow.poses.add(
            now_s, (pose.position.x, pose.position.y, yaw_of(pose.orientation)))
        self.task.note_position(pose.position.x, pose.position.y)

    def _confirm_stuck(self, now_s: float, sample: HealthSample) -> None:
        """Takilma onaylanirsa sinifi saklar, gunluge yazar ve (aciksa) goreve bildirir.

        Args:
            now_s: Tekduze saat [s].
            sample: Taze motion_health olcumu (yoksa bos).
        """
        confirmed = self.stuck_confirmer.step(now_s, sample)
        if not confirmed:
            return
        self.confirmed_stuck_class = confirmed
        text = stuck_text(confirmed, sample, self.stuck_confirmer.evidence)
        self.get_logger().warning(text)
        self.operator.decide('recovery', text)
        if self._value('stuck_action_enabled'):
            self.dispatch(Event.STUCK_DETECTED)

    def _publish_odom_hold(self, sample: HealthSample) -> None:
        """Teker odometrisi yaniltiyorsa EKF'nin teker ileri hizini tutmasini ister.

        Yalniz kurtarma surerken; odom_hold_in_follow aciksa tarama ile olculen iki teker
        patinaji normal suruste de tutulur.

        Args:
            sample: Taze motion_health olcumu (yoksa bos).
        """
        is_recovering = (self.task.state is TaskState.RECOVER or self.operator.is_busy
                         or (self.task.state is TaskState.RELOCALIZE
                             and self.task.is_relocalize_turning))
        if sample.ref_valid and self._value('odom_hold_only_without_lidar'):
            return
        if not is_recovering:
            if not self._value('odom_hold_in_follow'):
                return
            sample = replace(sample, classification=sample.classification & CLASS_SLIP_BOTH)
        if is_wheel_untrusted(
                sample, self._value('slip_linear_min'), self._value('slip_yaw_min')):
            self.odom_hold_pub.publish(Bool(data=True))

    def schedule_post_recovery_check(self) -> None:
        """Operator ya da basarisiz gorev manevrasindan hemen sonra konum duzeltmesi ister."""
        if self._value('relocalize_enabled'):
            self.post_check_due_s = time.monotonic()

    def _step_stationary_checks(self, now_s: float) -> None:
        """Robot dururken yapilan ek konum kontrolleri: operator kurtarmasi sonrasi ve engel.

        Sonuc gorevi kesmez; tarama oturmuyorsa ve arama daha iyi poz bulursa AMCL'ye verilir.

        Args:
            now_s: Tekduze saat [s].
        """
        if self.post_check_due_s is not None and now_s >= self.post_check_due_s:
            self.post_check_due_s = None
            is_idle = not self.task.is_active or self.task.is_held
            if is_idle and not self.operator.is_busy:
                self.start_localization_check(search=True, refine=True)
        if self.task.state is not TaskState.BLOCKED:
            self.blocked_since_s, self.is_blocked_checked = None, False
            return
        if self.blocked_since_s is None:
            self.blocked_since_s = now_s
        after_s = self._value('blocked_check_after_s')
        is_checking = self.loc_check is not None or self.search_job.is_pending
        if (after_s > 0.0 and not self.is_blocked_checked and not is_checking
                and self._value('relocalize_enabled')
                and now_s - self.blocked_since_s >= after_s):
            self.is_blocked_checked = True
            self.start_localization_check(search=True)

    def _publish_peripherals(self, mode: Mode, now_s: float) -> None:
        """Modun isik ve siren komutunu degisince ve araliklarla yeniden yayinlar.

        plc_driver yeniden baslarsa son komutu kaybeder; aralikli yayin onu geri getirir.

        Args:
            mode: Sistem modu.
            now_s: Tekduze saat [s].
        """
        command = self.peripherals.select(mode)
        if self.recovery_flow.is_warning:
            command = replace(command, buzzer=True)
        is_recent = now_s - self.last_peripheral_s < PERIPHERAL_REFRESH_S
        if command == self.last_peripheral and is_recent:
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
        state.message = (self.system.help_reason or self.motor.message or self.map_switch.message
                         or self.startup.message
                         or self.task.message)
        if self.was_stuck:
            state.message += f' [motion_health sinifi {self.stuck_class}]'
        state.map_id = self.bundle.map_id if self.bundle else ''
        state.floor = self.floor
        state.last_transition_reason = self.operator.last_reason
        state.task_held = self.task.is_held
        state.recovery_test_mode = self.task.config.hold_on_stuck
        self._fill_elevator_state(state)
        self.missions.fill_state(state)
        self.state_pub.publish(state)

    def _fill_elevator_state(self, state: ManagerState) -> None:
        """Asansor alanlarini doldurur; asama ya da onay surerken gorev durumunu ezer.

        Args:
            state: Doldurulan durum mesaji.
        """
        task = self.elevator.task
        if not task.is_active:
            return
        state.elevator_id = task.elevator_id
        state.elevator_stage = max(0, task.current_stage)
        state.elevator_step = task.step_name
        state.elevator_waiting_for = task.waiting_for
        state.elevator_target_floor = self.elevator.target_floor
        state.elevator_exit_door = self.elevator.exit_door
        state.elevator_clearance_m = float(self.elevator.clearance_m)
        if task.is_elevator_mode:
            state.task_state = (ManagerState.TASK_ELEVATOR_WAIT if task.waiting_for
                                else ManagerState.TASK_ELEVATOR)
            detail = f' [{self.elevator.step_name}]' if self.elevator.step_name else ''
            state.message = task.message + detail

    def shut_down(self) -> None:
        """Gorevi keser ve tum surec gruplarini kapatir."""
        # SIGINT ile kapanirken ROS baglami gecersizdir: yayin hata verir ve alt surecler acik
        # kalirdi. Iptaller yalniz baglam gecerliyken denenir.
        if rclpy.ok():
            self.elevator.shut_down()
            self.cancel_follow()
            self.cancel_recovery()
        self.search_job.shut_down()
        self.runner.stop_all()


def main(args: List[str] = None) -> None:
    """Dugumu baslatir; kapanirken tum surec gruplarini da kapatir.

    Args:
        args: Komut satiri argumanlari; None ise sys.argv.
    """
    rclpy.init(args=args)
    try:
        node = ManagerNode()
    except RuntimeError as error:
        rclpy.logging.get_logger('agv_manager').fatal(str(error))
        rclpy.try_shutdown()
        raise SystemExit(1) from error
    # SSH baglantisi koparsa SIGHUP gelir: surecleri kapatarak cikilmalidir.
    signal.signal(signal.SIGHUP, lambda *_: rclpy.try_shutdown())
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ikinci bir Ctrl+C ya da launch'in SIGTERM'i kapatmayi yarida kesmemelidir.
        for signal_number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(signal_number, signal.SIG_IGN)
        node.shut_down()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
