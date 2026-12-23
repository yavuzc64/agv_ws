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

"""Asansor yurutucusu: manager'in istedigi tek asamayi (ElevatorRide) rota boyunca surer.

Bu dugum kendiliginden hicbir sey baslatmaz, Nav2'yi, monitor profilini ve PLC alan modunu
yonetmez; bunlari yalniz agv_manager yapar (K27). Asama pozlardan olusan bir rotadir. Her segment:
1. Robot sonraki noktaya bakacak sekilde yerinde doner (yon hatasi 0.6 rad'i asarsa GatePass
   iptal eder).
2. agv_recovery GatePass ile robotun gercek konumundan sonraki noktaya lidarla ortalanarak gider.
Oda kapisindan girerken takilirsa yavasca geri cekilip yeniden denenir. Kabine girerken onde
stop_clearance_m kalinca ya da kabin noktasina varinca durulur. Kabinde donmeden once robotun
cevresi lidarla denetlenir.

Kullanici karari (2026-12-02: monitor ve PLC calismasa da olur, surtme riski kabul, govde 60x60):
agv_recovery komutlari monitor atlanarak twist_mux'a /cmd_vel_gate ile verilir (oncelik 20,
monitorun 10'undan yuksek, kolun 100'unden dusuk). Hiz tavani burada uygulanir.
"""

import math
from typing import List, Optional, Tuple

from action_msgs.msg import GoalStatus
from agv_manager.core import cabin_exit
from agv_manager.core import door_align
from agv_manager.core import elevator_route as route_math
from agv_manager.core.elevator_approach import front_clearance_m
from agv_manager.core.scan_match import upright_scan
from agv_manager.nodes.bag_recorder import BagRecorder
from agv_manager.nodes.manager_node import read_lidar_mount
from agv_nav_msgs.action import ElevatorRide, Recover
from geometry_msgs.msg import Pose, Twist
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

PHASE_DELAY = 'DELAY'
SIDE_CONTACT = 'govde yaninda temas'
PHASE_START = 'START'
PHASE_CHECK = 'CHECK'
PHASE_PIVOT = 'PIVOT'
PHASE_SEND = 'SEND'
PHASE_ACCEPT = 'ACCEPT'
PHASE_RUN = 'RUN'
PHASE_RETRY = 'RETRY'
PHASE_TURN = 'TURN'
PHASE_LIDAR = 'LIDAR'
PHASE_ALIGN = 'ALIGN'
PHASE_HOLD = 'HOLD'
PHASE_ESCAPE = 'ESCAPE'
KIND_GATE = 'GATE'
KIND_RETREAT = 'RETREAT'
STOP_PUBLISH_COUNT = 10
STAGE_LABELS = {route_math.STAGE_TO_FRONT: 'odaya_giris', route_math.STAGE_ENTER_CABIN: 'binis',
                route_math.STAGE_EXIT_CABIN: 'kabin_cikis',
                route_math.STAGE_TO_DOOR: 'odadan_cikis'}
BAG_TOPICS = ('/scan', '/tf', '/tf_static', '/wheel_odom', '/odometry/filtered', '/imu/yaw_rate',
              '/amcl_pose', '/cmd_vel', '/cmd_vel_gate', '/cmd_vel_recovery',
              '/agv_manager/state', '/plc/field_mode', '/plc/field_mode_state', '/rosout')
CANCEL_WAIT_S = 3.0
NO_POSE_WAIT_S = 3.0
SCAN_WAIT_S = 2.0
FEEDBACK_PERIOD_S = 0.5
SEGMENT_DONE_DISTANCE_M = 0.05
SHIFT_RATE_FILTER_S = 0.2   # [s] GatePass yanal turev suzgeci ile ayni


class _Job:
    """Suren asamanin durumu: rota, segment sirasi, evre ve bekleyen action istekleri."""

    def __init__(self, handle, route: List[route_math.Pose], axis_check: List[int],
                 exit_heading_rad: Optional[float], start_segment: int, now_s: float) -> None:
        """Asama durumunu baslatir.

        Args:
            handle: Action hedef tutamaci.
            route: Asamanin pozlari.
            axis_check: Eksen kontrolu yapilacak rota indeksleri.
            exit_heading_rad: Ilk segmentte donulecek yon [rad]; None ise sonraki noktaya.
            start_segment: Baslanacak segment.
            now_s: Dugum saati [s].
        """
        self.handle = handle
        self.stage = int(handle.request.stage)
        self.route = route
        self.axis_check = axis_check
        self.exit_heading_rad = exit_heading_rad
        self.index = start_segment
        self.attempts = 0
        self.turn_acc_rad: Optional[float] = None
        self.is_lidar_exit_done = False
        self.is_aligned = False
        self.align_state = 'measure'
        self.align_tries = 0
        self.align_turn_rad = 0.0
        self.align_drive_m = 0.0
        self.align_acc_rad = 0.0
        self.align_last_yaw_rad = 0.0
        self.align_from = (0.0, 0.0)
        self.lidar_state = 'turn'
        self.lidar_aligns = 0
        self.lidar_backs = 0
        self.lidar_back_from = (0.0, 0.0)
        self.lidar_back_m = 0.0
        self.lidar_recoveries = 0    # takilinca geri cekilip yeniden deneme sayisi
        self.lidar_retarget = False  # hizalamadan sonra kapi acikligi yeniden aranir
        self.lidar_give_up = False   # son geri cekilme: bitince asama basarisiz biter
        self.lidar_cause = ''
        self.blocked_since_s: Optional[float] = None
        self.lidar_target_yaw: Optional[float] = None
        self.lidar_locks = 0
        self.stall_from = (0.0, 0.0)
        self.stall_since_s = 0.0
        self.lidar_drive_m = 0.0
        self.lidar_cycle_s = 0.0
        self.lidar_clear_since_s: Optional[float] = None
        self.lidar_hold_since_s: Optional[float] = None
        self.shift_prev: Optional[Tuple[float, float]] = None
        self.shift_rate_m_s = 0.0
        self.cancel_kind = ''
        self.hold_reason = ''
        self.hold_clear_since_s: Optional[float] = None
        self.escapes = 0
        self.hold_count = 0          # engel beklemesi kac kez doldu (bu segmentte)
        self.guard_override = False  # bekleme bitti: onu engel yok sayilip denenir
        self.escape_side = 0.0
        self.escape_inside = False
        self.escape_state = 'back'
        self.escape_return = ''
        self.escape_from = (0.0, 0.0)
        self.escape_yaw_rad = 0.0
        self.is_backing_out = False
        self.lidar_flipped = False
        self.lidar_start_xy: Optional[Tuple[float, float]] = None
        self.turn_last_yaw_rad = 0.0
        self.phase = PHASE_DELAY
        self.step = 'START_DELAY'
        self.kind = KIND_GATE
        self.phase_started_s = now_s
        self.segment_started_s = now_s
        self.no_pose_since_s: Optional[float] = None
        self.recover_future: Optional[Future] = None
        self.recover_handle = None
        self.result_future: Optional[Future] = None
        self.cancel_sent_s: Optional[float] = None
        self.clearance_m = float('nan')
        self.last_feedback_s = 0.0
        self.done = Future()
        self.success = False
        self.reason = ''
        self.message = ''


class ElevatorExecutor(Node):
    """ElevatorRide action sunucusu: pivot, GatePass, geri cekilme ve kabin durusu."""

    def __init__(self) -> None:
        """Parametreleri okur, arayuzleri kurar ve zamanlayiciyi baslatir."""
        super().__init__('agv_elevator')
        self.lidar_upside_down = read_lidar_mount().upside_down
        self.points_cache: tuple = (None, [])
        self._declare_parameters()
        self.job: Optional[_Job] = None
        self.cabin_odom_xy: Optional[Tuple[float, float]] = None
        self.stop_burst = 0
        self.is_relaying = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scan: Optional[LaserScan] = None
        self.scan_stamp_s = 0.0
        self.recorder = BagRecorder(
            self.get_logger(), self._text('bag_dir'),
            list(self.get_parameter('bag_topics').value), self._number('bag_max_s'))
        self.speeds = route_math.SpeedSet(
            self._number('door_speed_mps'), self._number('door_retry_speed_mps'),
            self._number('route_speed_mps'), self._number('cabin_speed_mps'),
            self._number('cabin_enter_speed_mps'))
        self.create_subscription(LaserScan, self._text('scan_topic'), self._on_scan,
                                 qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, self._text('cmd_vel_topic'), 10)
        self.create_subscription(
            Twist, self._text('recovery_cmd_topic'), self._on_recovery_cmd, 10)
        self.recover_client = ActionClient(self, Recover, '/agv_recovery/recover')
        self.server = ActionServer(
            self, ElevatorRide, '/agv_elevator/ride', execute_callback=self._execute,
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(1.0 / self._number('control_rate_hz'), self._on_timer)
        self.get_logger().info("asansor yurutucusu hazir: istek agv_manager'dan gelir")

    # ---------------------------------------------------------------- parametreler

    def _declare(self, name: str, default, description: str) -> None:
        """Aciklamali bir parametre tanimlar.

        Args:
            name: Parametre adi.
            default: Varsayilan deger; tipi parametrenin tipini belirler.
            description: ASCII Turkce aciklama.
        """
        self.declare_parameter(name, default, ParameterDescriptor(description=description))

    def _number(self, name: str) -> float:
        """Sayisal parametrenin degerini dondurur.

        Args:
            name: Parametre adi.

        Returns:
            Deger.
        """
        return float(self.get_parameter(name).value)

    def _text(self, name: str) -> str:
        """Metin parametresinin degerini dondurur.

        Args:
            name: Parametre adi.

        Returns:
            Deger.
        """
        return str(self.get_parameter(name).value)

    def _declare_parameters(self) -> None:
        """Hiz, kapi, donus, kabin ve konu parametrelerini tanimlar."""
        self._declare('door_speed_mps', 0.18, 'Oda kapisi gecis hizi [m/s]')
        self._declare('door_retry_speed_mps', 0.18, 'Kapi gecisi yeniden deneme hizi [m/s]')
        self._declare('route_speed_mps', 0.225, 'Oda ici ara rota hizi [m/s]')
        self._declare('cabin_speed_mps', 0.225, 'Kabinden cikis hizi [m/s]')
        self._declare('cabin_enter_speed_mps', 0.45, 'Kabine giris hizi [m/s]')
        self._declare('cabin_slow_clearance_m', 0.80,
                      'Kabine giriste onde bu mesafenin altinda yavaslanir [m]; 0 kapatir')
        self._declare('cabin_slow_speed_mps', 0.225, 'Kabine giriste duvara yakin hiz [m/s]')
        self._declare('retreat_speed_mps', 0.10, 'Takilma sonrasi geri cekilme hizi [m/s]')
        self._declare('door_max_attempts', 3, 'Oda kapisi gecisi en fazla kac kez denenir')
        self._declare('gate_auto_retries', 3,
                      'Oda ve kabin cikisi parcasi takilinca onaysiz yeniden deneme sayisi')
        self._declare('gate_retry_wait_s', 1.0, 'Yeniden denemeden once bekleme [s]')
        self._declare('exit_heading_min_distance_m', 1.0,
                      'Hedef bundan yakinsa cikis yonu yerine hedefe bakilir [m]')
        self._declare('room_fallback_m', 10.0,
                      'Oda parcasinda sinir disi lidar yerine dogru izlenebilecek son mesafe [m]')
        self._declare('cabin_exit_fallback_m', 0.8,
                      'Kabin cikisinda ayni sinir [m]; asansor kapisi bunun disinda kalmali')
        self._declare('axis_tol_m', 0.15, 'Eksen kontrolunde azami yanal sapma [m]')
        self._declare('pivot_max_rad_s', 0.3, 'Yerinde donus azami aci hizi [rad/s]')
        self._declare('pivot_min_rad_s', 0.1, 'Yerinde donus asgari aci hizi [rad/s]')
        self._declare('pivot_tolerance_rad', 0.08, 'Donus bitis toleransi [rad]')
        self._declare('pivot_timeout_s', 40.0, 'Bir donus icin azami sure [s]')
        self._declare('door_align_enabled', False, 'Kabine girmeden once lidarla kapiyi ortala')
        self._declare('door_align_tol_m', 0.03, 'Bundan kucuk kayma duzeltilmez [m]')
        self._declare('door_align_angle_deg', 25.0, 'Ortalama manevrasinin donus acisi [derece]')
        self._declare('door_align_speed_mps', 0.10, 'Ortalama manevrasinin hizi [m/s]')
        self._declare('door_align_min_width_m', 0.66, 'Kapi bundan darsa girilmez [m]')
        self._declare('door_align_max_shift_m', 0.25, 'Duzeltilecek en buyuk kayma [m]')
        self._declare('door_align_front_margin_m', 0.10, 'Manevra sonunda kasaya kalan pay [m]')
        self._declare('door_align_near_m', 0.4, 'Kapi aranan pencerenin yakin siniri [m]')
        self._declare('door_align_far_m', 1.8, 'Kapi aranan pencerenin uzak siniri [m]')
        self._declare('door_axis_max_offset_m', 0.20,
                      'Oda kapisinda eksen izlemenin en buyuk yanal hatasi [m]')
        self._declare('guard_half_width_m', 0.28, 'Govde seridinin yarim eni (yavaslama) [m]')
        self._declare('guard_core_half_width_m', 0.20,
                      'Durduran orta seridin yarim eni; kenardaki kasa yalniz yavaslatir [m]')
        self._declare('exit_wall_stop_m', 0.40,
                      'Cikista karsi duvara bu kadar kalinca asama biter [m]')
        self._declare('cabin_overshoot_m', 0.30,
                      'Kabin noktasinin otesine, dip duvar aranarak gidilebilecek pay [m]')
        self._declare('back_out_min_cabin_m', 0.70,
                      'Kabin noktasina bundan uzak robot kabinden cikista geri cekilir [m]')
        self._declare('guard_stop_m', 0.10, 'Govde onunde bu bosluk kalinca durulur [m]')
        self._declare('guard_speed_gain', 1.0, 'Hiz tavani = kazanc x (bosluk - dur) [1/s]')
        self._declare('guard_min_speed_mps', 0.05, 'Durmadan onceki en dusuk hiz [m/s]')
        self._declare('guard_resume_margin_m', 0.10,
                      'Engel bu kadar daha acilinca kendiliginden devam edilir [m]')
        self._declare('guard_resume_side_margin_m', 0.02,
                      'Devam karari icin serit her yana bu kadar genis olculur [m]')
        self._declare('guard_resume_hold_s', 0.5,
                      'Devam icin boslugun kesintisiz kalacagi sure [s]')
        self._declare('block_wait_s', 15.0, 'Engel kalkmazsa bu sure sonra asama durur [s]')
        self._declare('contact_wait_s', 3.0,
                      'Yan temas bu sure surerse yeniden hizalanilir [s]')
        self._declare('wall_min_length_m', 0.45, 'Dip duvar: duz kismin en kisa boyu [m]')
        self._declare('wall_max_rms_m', 0.015, 'Dip duvar: dogrudan en buyuk sapma [m]')
        self._declare('wall_max_angle_deg', 30.0, 'Dip duvar: dikten en buyuk aci [derece]')
        self._declare('wall_depth_band_m', 0.40, 'Dip duvar: en yakin noktadan derinlik [m]')
        self._declare('exit_lidar_enabled', True,
                      'Kabin cikisi yon ve ortalamayi yalniz lidardan alir')
        self._declare('exit_open_range_m', 1.5, 'Bu mesafeden uzak isin kapi acikligi sayilir [m]')
        self._declare('exit_min_open_deg', 15.0, 'Bundan dar aciklik kapi sayilmaz [derece]')
        self._declare('exit_max_bearing_deg', 100.0, 'Kapi aramada bakilan en buyuk aci [derece]')
        self._declare('exit_k_bearing', 1.0, 'Aciklik yonu kazanci [1/s]')
        self._declare('exit_k_lateral', 2.0, 'Yan duvar ortalama P kazanci [rad/s per m]')
        self._declare('exit_kd_lateral', 4.0, 'Yan duvar ortalama D kazanci [rad/s per m/s]')
        self._declare('exit_side_window_back_m', 0.3, 'Yan duvar penceresi: base_link arkasi [m]')
        self._declare('exit_side_window_front_m', 0.8, 'Yan duvar penceresi: base_link onu [m]')
        self._declare('exit_side_max_m', 1.0, 'Bundan uzak yan noktalar yok sayilir [m]')
        self._declare('exit_side_rank', 3, 'Yan mesafe: en yakin bu siradaki nokta')
        self._declare('exit_min_drive_m', 0.3, 'Once en az bu kadar surulur [m]')
        self._declare('exit_drive_max_m', 2.5, 'Lidar cikisinin en uzun yolu [m]; sonra GatePass')
        self._declare('exit_clear_hold_s', 0.5, 'Iki yan duvar bu sure yoksa kapi gecildi [s]')
        self._declare('exit_blocked_wait_s', 120.0,
                      'Kabin cikisinda kapinin onu kapaliyken azami bekleme [s]')
        self._declare('exit_obstacle_ask_s', 5.0,
                      'Kabin cikisinda onde engel bu sure kalirsa izin istenir [s]')
        self._declare('exit_approach_max_deg', 90.0,
                      'Kapiya duvarlara gore en fazla bu aciyla gidilir; 90 kapatir [derece]')
        self._declare('exit_drive_angle_max_deg', 90.0,
                      'Surerken duvar acisi bunu asarsa geri cekilip hizalanir; 90 kapatir')
        self._declare('exit_align_max_count', 2, 'Kabin ici hizalama/geri cekilme hakki')
        self._declare('exit_align_check_max_m', 0.5,
                      'Surerken aci denetimi yalniz kabin icinde, ilk bu kadar yolda [m]')
        self._declare('exit_align_back_m', 0.30, 'Hizalama icin azami geri cekilme [m]')
        self._declare('exit_recover_max', 3,
                      'Kabin cikisi takilinca kendi kendine geri cekilip yeniden deneme hakki')
        self._declare('exit_recover_back_m', 0.5,
                      'Takilma sonrasi azami geri cekilme [m] (az once surulen yolda)')
        self._declare('exit_wall_min_points', 5, 'Duvar dogrusu icin bir yanda en az nokta')
        self._declare('exit_wall_min_span_m', 0.4, 'Duvar noktalarinin ileri yayilimi en az [m]')
        self._declare('hold_tries_before_push', 2,
                      'Oda icinde engel beklemesi bu kadar dolunca onu engel yok sayilip denenir')
        self._declare('exit_drive_timeout_s', 40.0, 'Lidar cikis surusunun azami suresi [s]')
        self._declare('stall_time_s', 3.0, 'Lidar surusunde bu sure ilerleme yoksa durulur [s]')
        self._declare('stall_progress_m', 0.03, 'Takilma sayilmamak icin gereken ilerleme [m]')
        self._declare('cabin_turn_after_enter_rad', math.pi,
                      'Kabine girince yerinde donulecek aci [rad] (pi: girilen kapiya bak); '
                      '0 kapatir')
        self._declare('front_turn_after_arrive_rad', math.pi,
                      'Odadan asansor onune gelince yerinde donulecek aci [rad] (pi: sirt '
                      'kabine, onay beklerken ekrana erisim); 0 kapatir')
        self._declare('narrow_lookahead_m', 0.4,
                      'Dar gecit icin base_link onunde bakilan uzaklik [m]')
        self._declare('narrow_side_margin_m', 0.08,
                      'Govde yaninda bundan az bosluk dar gecit sayilir [m]')
        self._declare('narrow_speed_mps', 0.15,
                      'Dar gecitte hiz tavani [m/s]; ortalamaya zaman tanir')
        self._declare('guard_contact_half_width_m', 0.29,
                      'Degme denetiminin yarim eni [m]; govde 0.30')
        self._declare('guard_contact_stop_m', 0.04,
                      'Govde eninde on kenara bundan yakin sey varsa durulur [m]')
        self._declare('escape_back_m', 0.12,
                      'Yan temasta geldigi yoldan geri gidilen ve sonra ilerlenen yol [m]')
        self._declare('escape_turn_rad', 0.15,
                      'Geri gelince burnun engelden cevrildigi aci [rad]')
        self._declare('escape_inside_back_m', 0.25, 'Govde yani surtuyorsa geri yol [m]')
        self._declare('escape_inside_turn_rad', 0.07, 'Govde yani surtuyorsa donus [rad]')
        self._declare('guard_rub_half_width_m', 0.31, 'Govde yaninda surtme sayilan yarim en [m]')
        self._declare('escape_speed_mps', 0.08, 'Kurtulma manevrasi hizi [m/s]')
        self._declare('escape_max_count', 3, 'Segment basina azami kurtulma manevrasi')
        self._declare('pivot_radius_m', 0.45, 'Donus icin merkezden bos yaricap [m]')
        self._declare('lidar_x_m', 0.25, 'Lidarin base_link x konumu [m]; robot.yaml lidar.x')
        self._declare('pivot_self_half_m', 0.30,
                      'Govde karesinin yarim kenari [m]; icindeki lidar noktalari engel sayilmaz')
        self._declare('pivot_nearest_rank', 3, 'Donus boslugu icin alinan en yakin nokta sirasi')
        self._declare('pivot_max_bearing_deg', 118.0,
                      'Donus boslugunda bakilan en buyuk isin acisi [derece]')
        self._declare('room_arrive_tol_m', 0.10,
                      'Oda ici parcada takilirsa hedefe bu kadar yakinsa varildi sayilir [m]')
        self._declare('segment_timeout_s', 200.0, 'Bir segment icin en uzun sure [s]')
        self._declare('stop_clearance_m', 0.40, 'Kabinde onde birakilacak mesafe [m]')
        self._declare('front_half_angle_deg', 15.0, 'On mesafe dilimi yarim acisi [derece]')
        self._declare('front_nearest_rank', 3, 'On mesafe icin alinan en yakin nokta sirasi')
        self._declare('lidar_to_front_edge_m', 0.05,
                      'Lidardan govdenin on kenarina uzaklik [m]; govde 0.30 - lidar 0.25')
        self._declare('start_delay_s', 2.0, 'Asama kabulunden harekete kadar bekleme [s]')
        self._declare('bag_enabled', True, 'Asama boyunca ros2 bag kaydi')
        self._declare('bag_dir', '~/agv_ws/test_logs/elevator_bags', 'Bag klasoru')
        self._declare('bag_ready_wait_s', 5.0,
                      'Kayit hazir degilse bekleme suresine eklenecek en fazla sure [s]')
        self._declare('bag_max_s', 600.0, 'Bir kaydin en uzun suresi [s]')
        self._declare('bag_topics', list(BAG_TOPICS), 'Kaydedilecek konular')
        self._declare('scan_timeout_s', 0.3, 'Tarama bundan yasliysa mesafe olculemez [s]')
        self._declare('control_rate_hz', 20.0, 'Denetim dongusu [Hz]')
        self._declare('scan_topic', '/scan', 'LaserScan konusu')
        self._declare('cmd_vel_topic', '/cmd_vel_gate', 'Monitoru atlayan twist_mux girdisi')
        self._declare('recovery_cmd_topic', '/cmd_vel_recovery', 'agv_recovery komut konusu')
        self._declare('relay_max_linear_mps', 0.45, 'Aktarilan komutun dogrusal hiz tavani [m/s]')
        self._declare('relay_max_angular_rad_s', 0.30, 'Aktarilan komut donme hizi tavani [rad/s]')

    # ---------------------------------------------------------------- girdiler

    def _now_s(self) -> float:
        """Saat degerini saniye olarak verir.

        Returns:
            Dugum saati [s].
        """
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_scan(self, message: LaserScan) -> None:
        """Son taramayi (ters monte lidarda duzeltilmis) ve geldigi zamani saklar.

        Args:
            message: Lidar taramasi.
        """
        if self.lidar_upside_down:
            message.ranges, message.angle_min = upright_scan(
                message.ranges, message.angle_min, message.angle_increment)
        self.scan = message
        self.scan_stamp_s = self._now_s()

    def _on_recovery_cmd(self, message: Twist) -> None:
        """Tavanlar ve yayinlar: GatePass komutunu monitoru atlayarak yayinlar.

        Args:
            message: agv_recovery'nin ilettigi komut.
        """
        if not self.is_relaying:
            return
        max_linear = self._number('relay_max_linear_mps')
        max_angular = self._number('relay_max_angular_rad_s')
        command = Twist()
        command.linear.x = max(-max_linear, min(max_linear, message.linear.x))
        command.angular.z = max(-max_angular, min(max_angular, message.angular.z))
        limit = self._cabin_slow_limit_mps()
        if command.linear.x > 0.0 and self.job is not None and self.job.kind == KIND_GATE:
            guard = self._guard_speed_mps(max_linear)
            limit = guard if limit is None else min(limit, guard)
        narrow = self._narrow_cap_mps(max_linear)
        limit = narrow if limit is None else min(limit, narrow)
        if limit is not None and abs(command.linear.x) > limit:
            # Donme hizi ayni oranda kuculur: yolun egriligi degismez.
            scale = limit / abs(command.linear.x)
            command.linear.x *= scale
            command.angular.z *= scale
        self.cmd_pub.publish(command)

    def _cabin_slow_limit_mps(self) -> Optional[float]:
        """Kabine giriste duvara yaklasinca uygulanacak hiz tavanini verir.

        Returns:
            Tavan [m/s]; yavaslama gerekmiyorsa None. Tarama olculemezse yavas tavan.
        """
        slow_below_m = self._number('cabin_slow_clearance_m')
        if (self.job is None or self.job.stage != route_math.STAGE_ENTER_CABIN
                or slow_below_m <= 0.0):
            return None
        clearance_m = self._front_clearance_m()
        if clearance_m is not None and clearance_m > slow_below_m:
            return None
        return self._number('cabin_slow_speed_mps')

    def _robot_pose(self) -> Optional[route_math.Pose]:
        """Robotun map cercevesindeki konumunu ve yonunu TF'ten okur.

        Returns:
            (x, y, yaw); TF yoksa None.
        """
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time()).transform
        except Exception:  # noqa: B902 - TF yoksa job no_pose bekler
            return None
        rotation = transform.rotation
        yaw_rad = math.atan2(2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                             1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z))
        return transform.translation.x, transform.translation.y, yaw_rad

    def _fresh_scan(self) -> Optional[LaserScan]:
        """Taze taramayi verir.

        Returns:
            Tarama; yoksa ya da bayatsa None.
        """
        if self.scan is None or self._now_s() - self.scan_stamp_s > self._number('scan_timeout_s'):
            return None
        return self.scan

    def _front_clearance_m(self) -> Optional[float]:
        """Taze taramadan onde kalan mesafeyi hesaplar.

        Returns:
            Mesafe [m]; tarama yok ya da yetersiz nokta varsa None.
        """
        scan = self._fresh_scan()
        if scan is None:
            return None
        return front_clearance_m(
            scan.ranges, scan.angle_min, scan.angle_increment,
            math.radians(self._number('front_half_angle_deg')), scan.range_min, scan.range_max,
            int(self.get_parameter('front_nearest_rank').value),
            self._number('lidar_to_front_edge_m'))

    # ---------------------------------------------------------------- action

    def _on_goal(self, goal: ElevatorRide.Goal) -> int:
        """Gecerli ve mesgul olmayan hedefi kabul eder.

        Args:
            goal: Istenen asama.

        Returns:
            Kabul ya da ret.
        """
        count = route_math.segment_count(goal.route)
        if self.job is not None:
            self.get_logger().warn('hedef reddedildi: baska asama suruyor')
            return GoalResponse.REJECT
        if goal.stage not in route_math.STAGES or goal.start_segment >= count:
            self.get_logger().warn(
                f'hedef reddedildi: asama {goal.stage}, segment {goal.start_segment}/{count}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute(self, goal_handle) -> ElevatorRide.Result:
        """Asamayi zamanlayici durum makinesiyle yurutur ve bitisini bekler.

        Args:
            goal_handle: Sunucu tarafindaki hedef tutamaci.

        Returns:
            Sonuc: basari, siradaki segment, neden ve mesaj.
        """
        request = goal_handle.request
        exit_heading = float(request.exit_heading)
        job = _Job(goal_handle, [_pose_tuple(pose) for pose in request.route],
                   [int(index) for index in request.axis_check],
                   exit_heading if math.isfinite(exit_heading) else None,
                   int(request.start_segment), self._now_s())
        if bool(self.get_parameter('bag_enabled').value):
            self.recorder.start(STAGE_LABELS[job.stage])
        self.job = job
        self.get_logger().info(
            f'asama {job.stage} basladi: {len(job.route)} nokta, segment {job.index}')
        await job.done
        self.job = None
        if job.reason == ElevatorRide.Result.REASON_CANCELED:
            goal_handle.canceled()
        elif job.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return ElevatorRide.Result(success=job.success, segment=job.index, reason=job.reason,
                                   message=job.message)

    # ---------------------------------------------------------------- durum makinesi

    def _set_phase(self, job: _Job, phase: str, step: str = '') -> None:
        """Evreyi degistirir.

        Args:
            job: Suren asama.
            phase: Yeni evre.
            step: Geri bildirimde gosterilecek adim; bos ise onceki kalir.
        """
        job.phase = phase
        job.phase_started_s = self._now_s()
        if step:
            job.step = step

    def _finish(self, job: _Job, success: bool, reason: str, message: str) -> None:
        """Asamayi bitirir: komutu keser, sifir hiz yayinlar, sonucu action'a iletir.

        Args:
            job: Suren asama.
            success: Basari.
            reason: ElevatorRide.Result.REASON_* degeri.
            message: ASCII Turkce aciklama.
        """
        if job.done.done():
            return
        if job.recover_handle is not None:
            job.recover_handle.cancel_goal_async()
        self.is_relaying = False
        self.stop_burst = STOP_PUBLISH_COUNT
        job.success, job.reason, job.message = success, reason, message
        if success and job.stage == route_math.STAGE_EXIT_CABIN:
            self.cabin_odom_xy = None
        text = f'asama {job.stage} bitti: {reason} (segment {job.index}): {message}'
        if success:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)
        job.done.set_result(True)

    def _on_timer(self) -> None:
        """Suren asamanin gecerli evresini bir kez isletir; yoksa durdurma komutunu yayinlar."""
        if self.stop_burst > 0:
            self.stop_burst -= 1
            self.cmd_pub.publish(Twist())
            if self.stop_burst == 0:
                self.recorder.stop()
        job = self.job
        if job is None or job.done.done():
            return
        if job.handle.is_cancel_requested:
            self._finish(job, False, ElevatorRide.Result.REASON_CANCELED, 'iptal istendi')
            return
        now_s = self._now_s()
        if job.phase == PHASE_DELAY:
            self.cmd_pub.publish(Twist())
            self._publish_feedback(job, now_s)
            waited_s = now_s - job.phase_started_s
            # Onaysiz gecilen asamalarda (oda onu ve kapi cikisi) hareketten once bekleme yok.
            is_confirmed_start = job.stage in (route_math.STAGE_ENTER_CABIN,
                                               route_math.STAGE_EXIT_CABIN)
            delay_s = self._number('start_delay_s') if is_confirmed_start else 0.0
            # Hareket, kayit taramayi yazmaya baslamadan baslamasin; kayit takilirsa beklenmez.
            is_recording = (self.recorder.is_ready()
                            or waited_s >= delay_s + self._number('bag_ready_wait_s'))
            if waited_s >= delay_s and is_recording:
                job.segment_started_s = now_s
                self._set_phase(job, PHASE_START)
            return
        if now_s - job.segment_started_s > self._number('segment_timeout_s'):
            self._finish(job, False, ElevatorRide.Result.REASON_TIMEOUT,
                         f'segment {job.index} suresi doldu')
            return
        pose = self._robot_pose()
        if pose is None:
            self._wait_for_pose(job, now_s)
            return
        job.no_pose_since_s = None
        self._publish_feedback(job, now_s)
        handlers = {PHASE_START: self._step_start, PHASE_CHECK: self._step_check,
                    PHASE_PIVOT: self._step_pivot, PHASE_SEND: self._step_send,
                    PHASE_ACCEPT: self._step_accept,
                    PHASE_RUN: self._step_run,
                    PHASE_RETRY: self._step_retry, PHASE_TURN: self._step_turn,
                    PHASE_LIDAR: self._step_lidar, PHASE_HOLD: self._step_hold,
                    PHASE_ALIGN: self._step_align, PHASE_ESCAPE: self._step_escape}
        handlers[job.phase](job, pose)

    def _wait_for_pose(self, job: _Job, now_s: float) -> None:
        """TF gelmediyse sifir hiz yayinlar; NO_POSE_WAIT_S'den uzun surerse asamayi bitirir.

        Args:
            job: Suren asama.
            now_s: Dugum saati [s].
        """
        self.cmd_pub.publish(Twist())
        if job.no_pose_since_s is None:
            job.no_pose_since_s = now_s
        elif now_s - job.no_pose_since_s > NO_POSE_WAIT_S:
            self._finish(job, False, ElevatorRide.Result.REASON_NO_POSE,
                         'robot konumu (map -> base_link) okunamadi')

    def _publish_feedback(self, job: _Job, now_s: float) -> None:
        """Geri bildirimi FEEDBACK_PERIOD_S'de bir yayinlar.

        Args:
            job: Suren asama.
            now_s: Dugum saati [s].
        """
        if now_s - job.last_feedback_s < FEEDBACK_PERIOD_S:
            return
        job.last_feedback_s = now_s
        clearance_m = self._front_clearance_m()
        job.clearance_m = float('nan') if clearance_m is None else float(clearance_m)
        job.handle.publish_feedback(ElevatorRide.Feedback(
            step=job.step, segment=job.index, segment_count=route_math.segment_count(job.route),
            front_clearance_m=job.clearance_m, message=f'{job.phase} {job.kind}'))

    def _target_xy(self, job: _Job) -> tuple:
        """Gecerli segmentin hedef noktasini verir.

        Args:
            job: Suren asama.

        Returns:
            Sonraki rota noktasinin (x, y) [m].
        """
        return job.route[job.index + 1][0], job.route[job.index + 1][1]

    def _target_heading_rad(self, job: _Job, pose: route_math.Pose) -> float:
        """Segmentin basinda donulecek yonu verir.

        Args:
            job: Suren asama.
            pose: Robot konumu.

        Returns:
            Yon [rad]; kabinden cikista hedef uzaktayken istekte verilen yon, yoksa sonraki
            noktaya bakis.
        """
        has_exit_heading = (job.stage == route_math.STAGE_EXIT_CABIN and job.index == 0
                            and job.exit_heading_rad is not None
                            and math.dist(pose[:2], self._target_xy(job))
                            > self._number('exit_heading_min_distance_m')
                            and math.dist(pose[:2], job.route[0][:2])
                            <= self._number('back_out_min_cabin_m'))
        if has_exit_heading:
            return job.exit_heading_rad
        return route_math.heading_to_rad((pose[0], pose[1]), self._target_xy(job))

    def _step_start(self, job: _Job, pose: route_math.Pose) -> None:
        """Segmentin basinda: bitmis mi, donus gerekiyor mu karar verir.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        job.segment_started_s = self._now_s()
        if job.index >= route_math.segment_count(job.route):
            self._finish(job, True, ElevatorRide.Result.REASON_OK, 'asama tamam')
            return
        target = self._target_xy(job)
        if (math.hypot(target[0] - pose[0], target[1] - pose[1]) < SEGMENT_DONE_DISTANCE_M
                or self._is_close_in_room(job, pose)):
            self._segment_done(job, pose)
            return
        if self._is_already_out(job, pose):
            self.get_logger().info('robot kabinden cikmis (asansor onu ya da odada); '
                                   'kabinden cikis asamasi tamam')
            job.index = route_math.segment_count(job.route)
            self._finish(job, True, ElevatorRide.Result.REASON_OK, 'kabinden cikildi')
            return
        if self._should_back_out(job, pose):
            self.get_logger().info('robot kabinde degil, kapi hattinda: geldigi hattan '
                                   'asansor onune geri cekiliyor')
            job.is_backing_out = True
            job.kind = KIND_RETREAT
            self._set_phase(job, PHASE_SEND, 'BACK_OUT')
            return
        if self._is_lidar_exit(job):
            self._set_phase(job, PHASE_CHECK, 'CABIN_TURN_CHECK')
            return
        error_rad = route_math.wrap_angle_rad(self._target_heading_rad(job, pose) - pose[2])
        if abs(error_rad) <= self._number('pivot_tolerance_rad'):
            self._start_gate(job)
            return
        needs_check = job.stage == route_math.STAGE_EXIT_CABIN
        self._set_phase(job, PHASE_CHECK if needs_check else PHASE_PIVOT,
                        'CABIN_TURN_CHECK' if needs_check else 'PIVOT')

    def _start_gate(self, job: _Job) -> None:
        """Hedefe donuldukten sonra GatePass'e gecer (aciksa kabine giriste once kapiyi ortalar).

        Args:
            job: Suren asama.
        """
        is_entry = job.stage == route_math.STAGE_ENTER_CABIN and job.index == 0
        if is_entry and not job.is_aligned and self.get_parameter('door_align_enabled').value:
            job.align_state = 'measure'
            self._set_phase(job, PHASE_ALIGN, 'DOOR_ALIGN')
            return
        job.kind = KIND_GATE
        self._set_phase(job, PHASE_SEND, 'GATE_PASS')

    def _exit_progress_m(self, job: _Job, pose: route_math.Pose) -> Tuple[float, float]:
        """Kabinden cikista kabin -> front hattindaki ilerlemeyi ve hattin boyunu verir.

        Args:
            job: Suren asama.
            pose: Robot konumu.

        Returns:
            (ilerleme, boy) [m].
        """
        cabin, front = job.route[0], job.route[1]
        length_m = math.hypot(front[0] - cabin[0], front[1] - cabin[1])
        if length_m < 1e-3:
            return 0.0, 0.0
        along_m = ((pose[0] - cabin[0]) * (front[0] - cabin[0])
                   + (pose[1] - cabin[1]) * (front[1] - cabin[1])) / length_m
        return along_m, length_m

    def _driven_from_cabin_m(self) -> Optional[float]:
        """Kabine girilen yerden beri odom ile olculen uzakligi verir.

        Returns:
            Uzaklik [m]; kabine giris bu surecte yapilmadiysa ya da odom yoksa None.
        """
        position = self._odom_xy()
        if position is None or self.cabin_odom_xy is None:
            return None
        return math.dist(position, self.cabin_odom_xy)

    def _is_already_out(self, job: _Job, pose: route_math.Pose) -> bool:
        """Kabinden cikis asamasinda robot zaten kabin disinda (front'a yakin ya da gecmis) mi.

        Kabin disinda AMCL guvenilirdir. Lidar cikisi bittikten sonra ya da asama robot odadayken
        yeniden baslatilinca, geride kalan front'a donmek icin GatePass kurulmaz (saha
        2026-12-21: robot odadan cikmisti, hat geriye bakti ve yon hatasiyla dort kez iptal etti).

        Args:
            job: Suren asama.
            pose: Robot konumu.

        Returns:
            Asama tamam sayilabilirse True.
        """
        if job.stage != route_math.STAGE_EXIT_CABIN or job.index != 0 or job.is_backing_out:
            return False
        along_m, length_m = self._exit_progress_m(job, pose)
        if length_m == 0.0:
            return False
        driven_m = self._driven_from_cabin_m()
        if driven_m is not None:
            return driven_m >= length_m - self._number('room_arrive_tol_m')
        cabin = job.route[0]
        far_m = math.hypot(cabin[0] - pose[0], cabin[1] - pose[1])
        facing_rad = route_math.wrap_angle_rad(
            math.atan2(cabin[1] - pose[1], cabin[0] - pose[0]) - pose[2])
        is_facing_cabin = abs(facing_rad) <= math.radians(60.0)
        return (along_m >= length_m - self._number('room_arrive_tol_m')
                or (far_m > max(self._number('back_out_min_cabin_m'), 0.6 * length_m)
                    and not is_facing_cabin))

    def _should_back_out(self, job: _Job, pose: route_math.Pose) -> bool:
        """Kabinden cikista robot kabine varmadan (kapi hattinda, kabine bakarak) mi duruyor.

        Ornek: kabine giris esikte durdu, sonra "bolgeden cik" verildi. O zaman kabinin icine
        surup donmek yerine geldigi hattan asansor onune duz geri cekilinir (arka kor ama hat az
        once gecildi).

        Args:
            job: Suren asama.
            pose: Robot konumu.

        Returns:
            Geri cekilmek gerekiyorsa True.
        """
        if (job.stage != route_math.STAGE_EXIT_CABIN or job.index != 0 or job.is_lidar_exit_done
                or job.is_backing_out):
            return False
        cabin = job.route[0]
        driven_m = self._driven_from_cabin_m()
        if driven_m is not None and driven_m < self._number('back_out_min_cabin_m'):
            return False
        if math.hypot(cabin[0] - pose[0], cabin[1] - pose[1]) <= self._number(
                'back_out_min_cabin_m'):
            return False
        facing_rad = route_math.wrap_angle_rad(
            math.atan2(cabin[1] - pose[1], cabin[0] - pose[0]) - pose[2])
        return abs(facing_rad) <= math.radians(60.0)

    def _is_lidar_exit(self, job: _Job) -> bool:
        """Kabin cikisinin ilk segmenti lidarla mi surulecek.

        Args:
            job: Suren asama.

        Returns:
            Lidar cikisi gerekiyorsa True.
        """
        return (job.stage == route_math.STAGE_EXIT_CABIN and job.index == 0
                and not job.is_lidar_exit_done
                and bool(self.get_parameter('exit_lidar_enabled').value))

    def _step_lidar(self, job: _Job, pose: route_math.Pose) -> None:
        """Kabinden lidarla cikar: once kapi acikligina doner, sonra yan duvarlari ortalar.

        AMCL yonu kullanilmaz (kabin haritada bilinmiyor); yalniz iki kapili kabinde dogru
        acikligi secmek icin beklenen yon ipucu olarak kullanilir. Iki yan duvar kaybolunca ya da
        exit_drive_max_m dolunca devri normal akisa (GatePass) birakir.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        now_s = self._now_s()
        scan = self._fresh_scan()
        if scan is None:
            self.cmd_pub.publish(Twist())
            if now_s - job.phase_started_s > SCAN_WAIT_S:
                self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                             'lidar cikisi: tarama yok')
            return
        if now_s - job.phase_started_s > self._number('exit_drive_timeout_s'):
            self._recover_exit(job, 'lidar cikisi suresi doldu')
            return
        hint_rad = 0.0
        if job.lidar_state == 'turn' and job.lidar_locks == 0 and job.exit_heading_rad is not None:
            hint_rad = route_math.wrap_angle_rad(job.exit_heading_rad - pose[2])
        sector = cabin_exit.pick_sector(cabin_exit.open_sectors(
            scan.ranges, scan.angle_min, scan.angle_increment, self._number('exit_open_range_m'),
            math.radians(self._number('exit_max_bearing_deg')),
            math.radians(self._number('exit_min_open_deg'))), hint_rad)
        if job.lidar_state == 'turn':
            self._lidar_turn(job, sector, pose)
        elif job.lidar_state in ('align', 'align_turn', 'back'):
            self._lidar_align(job)
        else:
            self._lidar_drive(job, scan, sector, now_s)

    def _wall_heading_rad(self) -> Optional[float]:
        """Kabin yan duvarlarinin robot eksenine gore yonu [rad]; olculemezse None."""
        points = self._scan_points()
        if points is None:
            return None
        return cabin_exit.wall_heading_rad(
            points, self._number('exit_side_window_back_m'),
            self._number('exit_side_window_front_m'), self._number('exit_side_max_m'),
            int(self.get_parameter('exit_wall_min_points').value),
            self._number('exit_wall_min_span_m'))

    def _begin_lidar_drive(self, job: _Job) -> None:
        """Kapiya surusu baslatir; yol sayaclari ve takilma izleyicisi sifirlanir."""
        job.lidar_state = 'drive'
        job.lidar_drive_m = 0.0
        job.lidar_cycle_s = self._now_s()
        job.lidar_clear_since_s = None
        job.stall_from = self._odom_xy() or (0.0, 0.0)
        job.lidar_start_xy = self.cabin_odom_xy or self._odom_xy()
        job.stall_since_s = self._now_s()
        job.shift_prev = None
        job.phase_started_s = self._now_s()   # hizalama suresi surus suresinden sayilmaz

    def _lidar_align(self, job: _Job) -> None:
        """Kapiya gitmeden once robotu kabin duvarlarina paralel hizalar; gerekirse geri cekilir.

        Duvar yonu exit_approach_max_deg'den buyukse yerinde doner ve yeniden olcer; hak
        (exit_align_max_count) biterse operatordan izin ister. Geri cekilme, az once surulen
        yolda duz geridir (arka lidar kor; kabinin dibine gidilmez).

        Args:
            job: Suren asama.
        """
        position, yaw_rad = self._odom_xy(), self._odom_yaw_rad()
        if job.lidar_state == 'back':
            back_m = job.lidar_back_m
            if (position is not None and math.dist(position, job.lidar_back_from) < back_m
                    and self._now_s() - job.phase_started_s < 2.0 * back_m / self._number(
                        'escape_speed_mps') + 2.0):
                command = Twist()
                command.linear.x = -self._number('escape_speed_mps')
                self.cmd_pub.publish(command)
                return
            self.cmd_pub.publish(Twist())
            if position is not None:
                job.lidar_drive_m = max(
                    0.0, job.lidar_drive_m - math.dist(position, job.lidar_back_from))
            if job.lidar_give_up:
                self._finish(
                    job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                    f'kabin cikisi: {job.lidar_cause}; '
                    f'{int(self.get_parameter("exit_recover_max").value)} geri cekilip deneme '
                    'sonuc vermedi, robot kabin icinde durdu')
                return
            job.lidar_state = 'align'
            return
        if job.lidar_state == 'align_turn':
            error_rad = (route_math.wrap_angle_rad(job.lidar_target_yaw - yaw_rad)
                         if yaw_rad is not None and job.lidar_target_yaw is not None else 0.0)
            if self._is_touching():
                self._recover_exit(job, 'kabin ici hizalamada donerken temas')
                return
            if abs(error_rad) <= self._number('pivot_tolerance_rad'):
                self.cmd_pub.publish(Twist())
                job.lidar_state = 'align'
                return
            command = Twist()
            command.angular.z = route_math.pivot_rate_rad_s(
                error_rad, self._number('pivot_min_rad_s'), self._number('pivot_max_rad_s'))
            self.cmd_pub.publish(command)
            return
        self.cmd_pub.publish(Twist())
        heading_rad = self._wall_heading_rad()
        if heading_rad is None or yaw_rad is None:
            self._start_or_retarget(job)
            return
        if abs(heading_rad) <= math.radians(self._number('exit_approach_max_deg')):
            self.get_logger().info(
                f'duvar acisi {math.degrees(heading_rad):+.1f} derece; kapiya gidiliyor')
            self._start_or_retarget(job)
            return
        if job.lidar_aligns >= int(self.get_parameter('exit_align_max_count').value):
            # Donulse de aci kuculmuyorsa olcum guvenilmezdir; surulurse robot kapidan capraz cikar
            # (saha 2026-12-22: 58 derece dondu, sonraki asama duvara surdu).
            self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                         f'kabin ici hizalanamadi: duvar acisi {math.degrees(heading_rad):+.1f} '
                         'derece')
            return
        job.lidar_aligns += 1
        job.lidar_target_yaw = route_math.wrap_angle_rad(yaw_rad + heading_rad)
        job.lidar_state = 'align_turn'
        self.get_logger().info(
            f'kabin ici hizalama ({job.lidar_aligns}): duvar acisi '
            f'{math.degrees(heading_rad):+.1f} derece')

    def _start_or_retarget(self, job: _Job) -> None:
        """Hizalama bitince surusu baslatir; geri cekilme sonrasi once kapiyi yeniden arar.

        Args:
            job: Suren asama.
        """
        if not job.lidar_retarget:
            self._begin_lidar_drive(job)
            return
        job.lidar_retarget = False
        job.lidar_state = 'turn'
        job.lidar_target_yaw = None
        job.lidar_locks = 0
        job.phase_started_s = self._now_s()

    def _recover_exit(self, job: _Job, cause: str) -> None:
        """Kabin cikisi takilinca operatore donmeden geri cekilir, hizalanir ve yeniden dener.

        Geri cekilme az once surulen yolda duz geridir (arka lidar kor), en fazla
        exit_recover_back_m. Sonra duvarlara gore hizalanir, kapi acikligi yeniden aranir ve surus
        yeniden baslar. exit_recover_max dolunca son bir geri cekilmeyle kabin icine donulur ve
        asama basarisiz biter; robot esikte birakilmaz.

        Args:
            job: Suren asama.
            cause: Takilma nedeni (gunluk ve sonuc mesaji icin).
        """
        self.cmd_pub.publish(Twist())
        now_s = self._now_s()
        position = self._odom_xy()
        limit = int(self.get_parameter('exit_recover_max').value)
        is_last = job.lidar_recoveries >= limit
        job.lidar_cause = cause
        job.phase_started_s = now_s
        back_m = min(self._number('exit_recover_back_m'), max(job.lidar_drive_m, 0.0))
        if position is None or back_m < 0.05:
            if is_last:
                self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                             f'kabin cikisi: {cause}; {limit} deneme sonuc vermedi')
                return
            job.lidar_state = 'align'
        else:
            job.lidar_back_from = position
            job.lidar_back_m = back_m
            job.lidar_state = 'back'
        if is_last:
            job.lidar_give_up = True
            self.get_logger().warn(f'kabin cikisi: {cause}; hak bitti, kabin icine geri cekiliyor')
            return
        job.lidar_recoveries += 1
        job.lidar_aligns = 0
        job.lidar_backs = 0
        job.lidar_retarget = True
        self.get_logger().warn(
            f'kabin cikisi: {cause}; geri cekilip yeniden hizalanacak '
            f'({job.lidar_recoveries}/{limit})')

    def _is_drive_misaligned(self, job: _Job) -> bool:
        """Surerken duvar acisi siniri asti ve geri cekilecek yol var mi.

        Args:
            job: Suren asama.

        Returns:
            Geri cekilip hizalanmasi gerekiyorsa True.
        """
        if (job.lidar_backs >= int(self.get_parameter('exit_align_max_count').value)
                or not 0.05 <= job.lidar_drive_m <= self._number('exit_align_check_max_m')):
            return False
        heading_rad = self._wall_heading_rad()
        return (heading_rad is not None
                and abs(heading_rad) > math.radians(self._number('exit_drive_angle_max_deg')))

    def _lidar_turn(self, job: _Job, sector, pose: route_math.Pose) -> None:
        """Kapi acikligini bir kez olcup kilitler ve oraya doner.

        Yon her taramada yeniden secilmez (ikinci aciklik gorunup kayboldukca robot salinirdi).
        Hedefe varinca bir kez daha olculur; kalan hata kucukse surus baslar.

        Args:
            job: Suren asama.
            sector: Secilen (orta aci, genislik); yoksa None.
            pose: Robot konumu; odom TF'i yoksa yonu kullanilir.
        """
        yaw_rad = self._odom_yaw_rad()
        yaw_rad = pose[2] if yaw_rad is None else yaw_rad
        if job.lidar_target_yaw is None:
            self.cmd_pub.publish(Twist())
            if job.lidar_locks == 0 and self._is_door_blocked(job, sector, pose):
                self._wait_at_door(job)
                return
            job.blocked_since_s = None
            if sector is None:
                if self._now_s() - job.phase_started_s <= SCAN_WAIT_S:
                    return
                nearest = self._pivot_nearest()
                if (not job.lidar_flipped and nearest is not None
                        and nearest[0] >= self._number('pivot_radius_m')):
                    # Kabinde dip duvara bakiliyor olabilir; kapi arkada, lidar arkayi gormez.
                    job.lidar_flipped = True
                    job.lidar_target_yaw = route_math.wrap_angle_rad(yaw_rad + math.pi)
                    self.get_logger().info('kapi acikligi onde gorulmuyor; 180 derece donuluyor')
                    return
                self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                             'lidar cikisi: kapi acikligi gorulmuyor (kapi kapali?)')
                return
            if (abs(sector[0]) <= self._number('pivot_tolerance_rad')
                    or job.lidar_locks >= 2):
                self.get_logger().info(
                    f'kapi acikligi onde: genislik {math.degrees(sector[1]):.0f} derece')
                job.lidar_state = 'align'
                return
            job.lidar_locks += 1
            job.lidar_target_yaw = route_math.wrap_angle_rad(yaw_rad + sector[0])
            self.get_logger().info(
                f'kapi yonu kilitlendi: {math.degrees(sector[0]):+.0f} derece')
            return
        error_rad = route_math.wrap_angle_rad(job.lidar_target_yaw - yaw_rad)
        if abs(error_rad) <= self._number('pivot_tolerance_rad'):
            self.cmd_pub.publish(Twist())
            job.lidar_target_yaw = None
            job.phase_started_s = self._now_s()   # yeni yonde tarama bekleme suresi bastan
            return
        command = Twist()
        command.angular.z = route_math.pivot_rate_rad_s(
            error_rad, self._number('pivot_min_rad_s'), self._number('pivot_max_rad_s'))
        self.cmd_pub.publish(command)

    def _is_door_blocked(self, job: _Job, sector, pose: route_math.Pose) -> bool:
        """Soyler: robot kapiya bakiyor ama kapinin onu kapali mi (insan, esya, kapanan kapi).

        Bu durumda donulmez: aciklik yok diye 180 donmek ya da yandaki bosluga yonelmek yerine
        beklenir. Kapi yonu harita pozundan yalniz kabaca (on yari mi arka mi) alinir.

        Args:
            job: Suren asama.
            sector: Secilen (orta aci, genislik); yoksa None.
            pose: Robot konumu.

        Returns:
            Kapi onde bekleniyor ama o yonde aciklik yoksa True.
        """
        if job.exit_heading_rad is None:
            return False
        door_rad = route_math.wrap_angle_rad(job.exit_heading_rad - pose[2])
        if abs(door_rad) > math.radians(60.0):
            return False
        return sector is None or abs(sector[0] - door_rad) > math.radians(35.0)

    def _wait_at_door(self, job: _Job) -> None:
        """Kapinin onu acilana kadar durur; exit_blocked_wait_s dolarsa onay bekler.

        Args:
            job: Suren asama.
        """
        now_s = self._now_s()
        if job.blocked_since_s is None:
            job.blocked_since_s = now_s
            self.get_logger().warn('kabin cikisi: kapinin onu kapali; donmeden bekleniyor')
        elif now_s - job.blocked_since_s > self._number('exit_blocked_wait_s'):
            self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                         'kabin cikisi: kapinin onu acilmadi')
        job.phase_started_s = now_s   # bekleme, surus suresinden sayilmaz

    def _lidar_drive(self, job: _Job, scan: LaserScan, sector, now_s: float) -> None:
        """Yan duvarlari yanal PD ile ortalayarak kapidan cikar; duvarlar kaybolunca devreder.

        Hareket kesilmez: hiz govde onundeki bosluga gore azalir, guard_stop_m'de durulup engelin
        kalkmasi beklenir (block_wait_s). Takilma yalniz ilerleme komutu varken sayilir.

        Args:
            job: Suren asama.
            scan: Taze tarama.
            sector: Secilen aciklik; yoksa yalniz yan duvarlarla surulur.
            now_s: Dugum saati [s].
        """
        dt_s = max(0.0, now_s - job.lidar_cycle_s)
        job.lidar_cycle_s = now_s
        side = self._escape_side(job)
        if side is not None:
            job.escape_side = side
            self._start_escape(job, PHASE_LIDAR)
            return
        guard_m = self._guard_clearance_m()
        speed_mps = self._speed_for_clearance(float(self.speeds.cabin_mps))
        speed_mps = min(speed_mps, self._narrow_cap_mps(float(self.speeds.cabin_mps)))
        if job.lidar_hold_since_s is not None:
            wide_m = self._core_clearance_m(self._number('guard_resume_side_margin_m'))
            if (wide_m is not None and wide_m <= self._number('guard_stop_m')
                    + self._number('guard_resume_margin_m') or self._is_touching()):
                speed_mps = 0.0
            else:
                self.get_logger().info('kabin cikisi: engel kalkti, devam')
                job.lidar_hold_since_s = None
        if speed_mps <= 0.0:
            self.cmd_pub.publish(Twist())
            if job.lidar_hold_since_s is None:
                job.lidar_hold_since_s = now_s
                self.get_logger().warn(
                    f'kabin cikisi: govde onunde engel {guard_m:.2f} m; durup bekleniyor')
            elif now_s - job.lidar_hold_since_s > self._number('exit_obstacle_ask_s'):
                self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                             f'kabin cikisi: onde engel kalkmadi ({guard_m:.2f} m)')
            job.phase_started_s = now_s   # bekleme, surus suresinden sayilmaz
            job.stall_from = self._odom_xy() or job.stall_from
            job.stall_since_s = now_s
            job.shift_prev = None
            return
        position = self._odom_xy()
        if position is not None and job.lidar_start_xy is not None:
            job.lidar_drive_m = math.dist(position, job.lidar_start_xy)
        if self._is_drive_misaligned(job):
            self.cmd_pub.publish(Twist())
            job.lidar_backs += 1
            job.lidar_back_from = position or job.lidar_back_from
            job.lidar_back_m = min(self._number('exit_align_back_m'), job.lidar_drive_m)
            job.phase_started_s = now_s
            job.lidar_state = 'back'
            self.get_logger().warn(
                'kapiya yaklasma acisi buyuk: geri cekilip kabin icinde hizalanacak '
                f'({job.lidar_backs})')
            return
        else:
            job.lidar_drive_m += speed_mps * dt_s
        _, exit_length_m = self._exit_progress_m(job, (0.0, 0.0, 0.0))
        if exit_length_m > 0.0 and job.lidar_drive_m >= exit_length_m:
            # Kabin noktasindan front'a kadarki yol kadar gidildi: asansor onundeyiz. Odada yan
            # duvarlar kaybolmadigi icin "kapi gecildi" sarti gelmeyebilir (saha 2026-12-21: robot
            # oda duvarina, bir sonrakinde oda kapisindan disari kadar surdu).
            self.cmd_pub.publish(Twist())
            self.get_logger().info(
                f'lidar cikisi bitti: {job.lidar_drive_m:.2f} m gidildi (kabin -> asansor onu '
                f'{exit_length_m:.2f} m); kabinden cikildi')
            job.is_lidar_exit_done = True
            self._finish(job, True, ElevatorRide.Result.REASON_OK, 'kabinden cikildi')
            return
        left_m, right_m = cabin_exit.side_distances(
            scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
            self._number('lidar_x_m'), self._number('exit_side_window_back_m'),
            self._number('exit_side_window_front_m'), self._number('exit_side_max_m'),
            int(self.get_parameter('exit_side_rank').value))
        if left_m is None and right_m is None:
            if job.lidar_clear_since_s is None:
                job.lidar_clear_since_s = now_s
        else:
            job.lidar_clear_since_s = None
        is_clear = (job.lidar_clear_since_s is not None
                    and now_s - job.lidar_clear_since_s >= self._number('exit_clear_hold_s')
                    and job.lidar_drive_m >= self._number('exit_min_drive_m'))
        # Karsidaki oda duvarina yaklasildiysa cikilmistir: duvara dayanmadan asama biter. Govde
        # kapi cizgisini gecmeden bitmez (iki yan duvar penceresi bos): yoksa robot yari kabinde
        # kalir (saha 2026-12-22: 1.07 m, onde duvar 0.29 m, konum dogrulanamadi).
        is_door_passed = job.lidar_clear_since_s is not None
        if (is_door_passed and exit_length_m > 0.0 and job.lidar_drive_m >= 0.6 * exit_length_m
                and guard_m is not None and guard_m <= self._number('exit_wall_stop_m')):
            self.cmd_pub.publish(Twist())
            self.get_logger().info(
                f'lidar cikisi bitti: {job.lidar_drive_m:.2f} m gidildi, onde duvar '
                f'{guard_m:.2f} m; kabinden cikildi')
            job.is_lidar_exit_done = True
            self._finish(job, True, ElevatorRide.Result.REASON_OK, 'kabinden cikildi')
            return
        if position is not None:
            if math.dist(position, job.stall_from) >= self._number('stall_progress_m'):
                job.stall_from, job.stall_since_s = position, now_s
            elif now_s - job.stall_since_s > self._number('stall_time_s'):
                self._recover_exit(job, 'robot ilerlemiyor (esikte ya da engelde takildi)')
                return
        if is_clear or job.lidar_drive_m >= self._number('exit_drive_max_m'):
            self.cmd_pub.publish(Twist())
            self.get_logger().info(
                f'lidar cikisi bitti: yaklasik {job.lidar_drive_m:.2f} m, '
                f'{"kapi gecildi" if is_clear else "yol siniri"}; GatePass devralir')
            job.is_lidar_exit_done = True
            self._set_phase(job, PHASE_START)
            return
        self._update_shift_rate(job, left_m, right_m, now_s)
        command = Twist()
        command.linear.x = speed_mps
        command.angular.z = cabin_exit.steer_rad_s(
            left_m, right_m,
            0.0 if sector is None or abs(sector[0]) > math.radians(30.0) else sector[0],
            self._number('exit_k_bearing'), self._number('exit_k_lateral'),
            self._number('relay_max_angular_rad_s'), job.shift_rate_m_s,
            self._number('exit_kd_lateral'))
        self.cmd_pub.publish(command)

    @staticmethod
    def _update_shift_rate(job: _Job, left_m: Optional[float], right_m: Optional[float],
                           now_s: float) -> None:
        """Yanal hatanin (sol - sag) / 2 degisim hizini suzerek gunceller.

        Iki yan birlikte gorulmezse turev sifirlanir (kaynak degisimi sicrama uretmesin).

        Args:
            job: Suren asama.
            left_m: Sol duvar [m].
            right_m: Sag duvar [m].
            now_s: Dugum saati [s].
        """
        if left_m is None or right_m is None:
            job.shift_prev, job.shift_rate_m_s = None, 0.0
            return
        shift_m = (left_m - right_m) / 2.0
        if job.shift_prev is not None and now_s - job.shift_prev[1] > 1e-3:
            raw = (shift_m - job.shift_prev[0]) / (now_s - job.shift_prev[1])
            job.shift_rate_m_s += (raw - job.shift_rate_m_s) * min(
                1.0, (now_s - job.shift_prev[1]) / SHIFT_RATE_FILTER_S)
        job.shift_prev = (shift_m, now_s)

    def _scan_points(self):
        """Taze taramayi base_link noktalarina cevirir.

        Returns:
            (x, y) listesi; tarama yoksa None.
        """
        scan = self._fresh_scan()
        if scan is None:
            return None
        if self.points_cache[0] is not scan:
            self.points_cache = (scan, door_align.scan_points(
                scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                scan.range_max, self._number('lidar_x_m')))
        return self.points_cache[1]

    def _narrow_cap_mps(self, max_mps: float) -> float:
        """Dar gecitte (kapi, kasa) hiz tavanini dusurur.

        Args:
            max_mps: Dar olmayan yerdeki tavan [m/s].

        Returns:
            Hiz tavani [m/s]; tarama yoksa dar gecit tavani.
        """
        points = self._scan_points()
        half_m = self._number('pivot_self_half_m') + self._number('narrow_side_margin_m')
        if points is not None and not cabin_exit.is_narrow(
                points, self._number('exit_side_window_back_m'),
                self._number('narrow_lookahead_m'),
                self._number('guard_core_half_width_m'), half_m,
                int(self.get_parameter('pivot_nearest_rank').value)):
            return max_mps
        return min(max_mps, self._number('narrow_speed_mps'))

    def _odom_xy(self) -> Optional[Tuple[float, float]]:
        """Teker kaynakli (odom -> base_link) konumu verir.

        Returns:
            (x, y) [m]; odom TF'i yoksa None.
        """
        try:
            moved = self.tf_buffer.lookup_transform(
                'odom', 'base_link', rclpy.time.Time()).transform.translation
        except Exception:  # noqa: B902 - TF yoksa manevra yapilmaz
            return None
        return moved.x, moved.y

    def _step_align(self, job: _Job, pose: route_math.Pose) -> None:
        """Kapiyi lidardan olcup gerekiyorsa don-ilerle-geri don ile ortalar.

        Kapi gorulmezse ya da manevraya yer yoksa oldugu gibi devam eder; kapi govdeden
        darsa asama basarisiz biter.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        now_s = self._now_s()
        if now_s - job.phase_started_s > self._number('pivot_timeout_s'):
            self.cmd_pub.publish(Twist())
            self._finish(job, False, ElevatorRide.Result.REASON_TIMEOUT,
                         'kapi ortalama suresi doldu')
            return
        if job.align_state == 'measure':
            self._align_measure(job, now_s)
            return
        yaw_rad = self._odom_yaw_rad()
        position = self._odom_xy()
        if yaw_rad is None or position is None:
            self.cmd_pub.publish(Twist())
            return
        command = Twist()
        if job.align_state == 'drive':
            points = self._scan_points()
            clearance_m = None if points is None else door_align.corridor_clearance_m(
                points, self._number('guard_half_width_m') - 0.05,
                self._number('lidar_x_m') + self._number('lidar_to_front_edge_m'))
            is_blocked = (clearance_m is not None
                          and clearance_m < self._number('door_align_front_margin_m'))
            if math.dist(position, job.align_from) >= job.align_drive_m or is_blocked:
                self.cmd_pub.publish(Twist())
                job.align_state = 'back'
                job.align_acc_rad, job.align_last_yaw_rad = 0.0, yaw_rad
                job.phase_started_s = now_s
                return
            command.linear.x = self._number('door_align_speed_mps')
            self.cmd_pub.publish(command)
            return
        job.align_acc_rad += route_math.wrap_angle_rad(yaw_rad - job.align_last_yaw_rad)
        job.align_last_yaw_rad = yaw_rad
        target_rad = job.align_turn_rad if job.align_state == 'turn' else -job.align_turn_rad
        error_rad = target_rad - job.align_acc_rad
        if abs(error_rad) <= self._number('pivot_tolerance_rad') / 2.0:
            self.cmd_pub.publish(Twist())
            job.phase_started_s = now_s
            if job.align_state == 'turn':
                job.align_state = 'drive'
                job.align_from = position
            else:
                job.align_state = 'measure'
            return
        command.angular.z = route_math.pivot_rate_rad_s(
            error_rad, self._number('pivot_min_rad_s'), self._number('pivot_max_rad_s'))
        self.cmd_pub.publish(command)

    def _align_measure(self, job: _Job, now_s: float) -> None:
        """Robot dururken kapiyi olcer; manevrayi baslatir ya da ortalamayi bitirir.

        Args:
            job: Suren asama.
            now_s: Dugum saati [s].
        """
        self.cmd_pub.publish(Twist())
        if now_s - job.phase_started_s < self._number('gate_retry_wait_s'):
            return
        points = self._scan_points()
        gap = None if points is None else door_align.narrowest_gap(
            points, self._number('door_align_near_m'), self._number('door_align_far_m'), 1.0)
        note = ''
        if gap is None:
            note = 'kapi kasasi gorulmedi'
        elif gap.width_m < self._number('door_align_min_width_m'):
            self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                         f'kapi dar: {gap.width_m:.2f} m')
            return
        elif abs(gap.shift_m) <= self._number('door_align_tol_m'):
            note = f'kapi ortali (kayma {gap.shift_m:+.2f} m, genislik {gap.width_m:.2f} m)'
        elif job.align_tries >= 2 or abs(gap.shift_m) > self._number('door_align_max_shift_m'):
            note = f'kayma {gap.shift_m:+.2f} m duzeltilemedi'
        else:
            angle_rad = math.radians(self._number('door_align_angle_deg'))
            drive_m = abs(gap.shift_m) / math.sin(angle_rad)
            front_edge_m = self._number('lidar_x_m') + self._number('lidar_to_front_edge_m')
            room_m = gap.ahead_m - drive_m * math.cos(angle_rad) - front_edge_m
            yaw_rad = self._odom_yaw_rad()
            nearest = self._pivot_nearest()
            if (yaw_rad is None or nearest is None
                    or nearest[0] < self._number('pivot_radius_m')
                    or room_m < self._number('door_align_front_margin_m')):
                note = f'kayma {gap.shift_m:+.2f} m, manevraya yer ya da odom yok'
            else:
                job.align_tries += 1
                job.align_turn_rad = math.copysign(angle_rad, gap.shift_m)
                job.align_drive_m = drive_m
                job.align_acc_rad, job.align_last_yaw_rad = 0.0, yaw_rad
                job.align_state = 'turn'
                job.phase_started_s = now_s
                self.get_logger().info(
                    f'kapi ortalama {job.align_tries}: kayma {gap.shift_m:+.2f} m, genislik '
                    f'{gap.width_m:.2f} m, {drive_m:.2f} m gidilecek')
                return
        self.get_logger().info(note)
        job.is_aligned = True
        self._start_gate(job)

    def _pivot_nearest(self):
        """Donus icin robotun cevresindeki en yakin lidar noktasini verir.

        Returns:
            (mesafe, ileri, sol) [m]; tarama yoksa None.
        """
        scan = self._fresh_scan()
        if scan is None:
            return None
        return route_math.pivot_nearest_point(
            scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
            self._number('lidar_x_m'), self._number('pivot_self_half_m'),
            int(self.get_parameter('pivot_nearest_rank').value),
            math.radians(self._number('pivot_max_bearing_deg')))

    def _odom_yaw_rad(self) -> Optional[float]:
        """Teker ve IMU kaynakli (odom -> base_link) yonu verir; AMCL'den bagimsizdir.

        Returns:
            Yon [rad]; odom TF'i yoksa None.
        """
        try:
            rotation = self.tf_buffer.lookup_transform(
                'odom', 'base_link', rclpy.time.Time()).transform.rotation
        except Exception:  # noqa: B902 - TF yoksa map yonune dusulur
            return None
        return math.atan2(2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                          1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z))

    def _turn_after(self, stage: int) -> Tuple[float, str]:
        """Asama sonunda donulecek bagil aciyi ve varilan yeri verir.

        Args:
            stage: Asama (STAGE_*).

        Returns:
            (aci [rad], mesaj basi); donus yoksa aci 0.
        """
        if stage == route_math.STAGE_ENTER_CABIN:
            return self._number('cabin_turn_after_enter_rad'), 'kabine girildi'
        if stage == route_math.STAGE_TO_FRONT:
            return self._number('front_turn_after_arrive_rad'), 'asansor onune gelindi'
        return 0.0, ''

    def _step_turn(self, job: _Job, pose: route_math.Pose) -> None:
        """Kabinde ya da asansor onunde yerinde bagil olarak doner (varsayilan 180 derece).

        Donus kabin ici AMCL yonune degil, baslangictan beri olculen bagil yone dayanir (odom
        TF'i; yoksa map yonu). Cevrede yer yoksa ya da tarama yoksa donulmez, kabine girildi
        sayilir. Donus yalniz kabinde durduktan sonra yapilir; esik takilmasi donusu etkilemez.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        now_s = self._now_s()
        angle_rad, place = self._turn_after(job.stage)
        if job.turn_acc_rad is None:
            nearest = self._pivot_nearest()
            if nearest is None:
                if now_s - job.phase_started_s > SCAN_WAIT_S:
                    self._finish(job, True, ElevatorRide.Result.REASON_OK,
                                 f'{place}; donulmedi (tarama yok)')
                return
            if nearest[0] < self._number('pivot_radius_m'):
                self._finish(job, True, ElevatorRide.Result.REASON_OK,
                             f'{place}; donulmedi (en yakin nokta {nearest[0]:.2f} m)')
                return
            yaw_rad = self._odom_yaw_rad()
            job.turn_last_yaw_rad = pose[2] if yaw_rad is None else yaw_rad
            job.turn_acc_rad = 0.0
            job.phase_started_s = now_s
            return
        yaw_rad = self._odom_yaw_rad()
        yaw_rad = pose[2] if yaw_rad is None else yaw_rad
        job.turn_acc_rad += route_math.wrap_angle_rad(yaw_rad - job.turn_last_yaw_rad)
        job.turn_last_yaw_rad = yaw_rad
        error_rad = abs(angle_rad) - abs(job.turn_acc_rad)
        if error_rad <= self._number('pivot_tolerance_rad'):
            self.cmd_pub.publish(Twist())
            self._finish(job, True, ElevatorRide.Result.REASON_OK,
                         f'{place}; donuldu {math.degrees(job.turn_acc_rad):.0f} derece')
            return
        if now_s - job.phase_started_s > self._number('pivot_timeout_s'):
            self.cmd_pub.publish(Twist())
            self._finish(job, False, ElevatorRide.Result.REASON_TIMEOUT,
                         f'{place}; donus suresi doldu')
            return
        command = Twist()
        command.angular.z = math.copysign(route_math.pivot_rate_rad_s(
            error_rad, self._number('pivot_min_rad_s'), self._number('pivot_max_rad_s')),
            angle_rad)
        self.cmd_pub.publish(command)

    def _step_check(self, job: _Job, pose: route_math.Pose) -> None:
        """Kabinde donmeden once cevre boslugunu denetler.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        nearest = self._pivot_nearest()
        if nearest is None:
            if self._now_s() - job.phase_started_s > SCAN_WAIT_S:
                self._finish(job, False, ElevatorRide.Result.REASON_PIVOT_BLOCKED,
                             'donus boslugu olculemedi (tarama yok)')
            return
        clearance_m, x_m, y_m = nearest
        if clearance_m < self._number('pivot_radius_m'):
            self._finish(job, False, ElevatorRide.Result.REASON_PIVOT_BLOCKED,
                         f'donus icin bosluk yok: en yakin nokta {clearance_m:.2f} m, '
                         f'gereken {self._number("pivot_radius_m"):.2f} m '
                         f'(nokta ileri {x_m:+.2f}, sol {y_m:+.2f})')
            return
        if self._is_lidar_exit(job):
            job.lidar_state = 'turn'
            job.lidar_target_yaw = None
            job.lidar_locks = 0
            job.lidar_aligns = job.lidar_backs = 0
            self._set_phase(job, PHASE_LIDAR, 'LIDAR_EXIT_TURN')
            return
        self._set_phase(job, PHASE_PIVOT, 'PIVOT')

    def _step_pivot(self, job: _Job, pose: route_math.Pose) -> None:
        """Hedefe bakana kadar yavasca yerinde doner.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        if self._now_s() - job.phase_started_s > self._number('pivot_timeout_s'):
            self.cmd_pub.publish(Twist())
            self._finish(job, False, ElevatorRide.Result.REASON_TIMEOUT, 'donus suresi doldu')
            return
        error_rad = route_math.wrap_angle_rad(self._target_heading_rad(job, pose) - pose[2])
        if abs(error_rad) <= self._number('pivot_tolerance_rad'):
            self.cmd_pub.publish(Twist())
            self.get_logger().info(f'donuldu, kalan aci {error_rad:.3f} rad')
            self._start_gate(job)
            return
        command = Twist()
        command.angular.z = route_math.pivot_rate_rad_s(
            error_rad, self._number('pivot_min_rad_s'), self._number('pivot_max_rad_s'))
        self.cmd_pub.publish(command)

    def _build_goal(self, job: _Job, pose: route_math.Pose) -> Recover.Goal:
        """Kurar: GatePass ya da geri cekilme hedefini.

        Args:
            job: Suren asama.
            pose: Robot konumu.

        Returns:
            Recover hedefi; hat robotun gercek konumundan baslar.
        """
        target = self._target_xy(job)
        count = route_math.segment_count(job.route)
        if job.kind == KIND_RETREAT and job.is_backing_out:
            # Kapi hattindan asansor onune: hat kabin -> front, robot kabine bakarak geri gider.
            goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_EXIT, gate_reverse=True)
            goal.gate_from.x, goal.gate_from.y = job.route[0][0], job.route[0][1]
            goal.gate_to.x, goal.gate_to.y = job.route[1][0], job.route[1][1]
            goal.gate_speed = float(self._number('retreat_speed_mps'))
            return goal
        if job.kind == KIND_RETREAT:
            # Ilerleme gate_from'dan olculur; robot kapidayken nokta gerisinde kalirsa ilerleme
            # negatif gorunur. gate_from kapinin ilerisine (door_in) konur, robot onun onundedir.
            goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_EXIT, gate_reverse=True)
            goal.gate_from.x, goal.gate_from.y = job.route[1][0], job.route[1][1]
            goal.gate_to.x, goal.gate_to.y = job.route[0][0], job.route[0][1]
            goal.gate_speed = float(self._number('retreat_speed_mps'))
            return goal
        goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_PASS)
        goal.gate_from.x, goal.gate_from.y = self._gate_start_xy(job, pose, count)
        if job.stage == route_math.STAGE_ENTER_CABIN:
            dx, dy = target[0] - pose[0], target[1] - pose[1]
            length_m = math.hypot(dx, dy)
            if length_m > 0.3:
                overshoot_m = self._number('cabin_overshoot_m')
                target = (target[0] + overshoot_m * dx / length_m,
                          target[1] + overshoot_m * dy / length_m)
        goal.gate_to.x, goal.gate_to.y = target
        goal.gate_speed = float(route_math.segment_speed_mps(
            job.stage, job.index, count, job.attempts, self.speeds))
        goal.gate_path_fallback_m = float(self._path_fallback_m(job, count))
        return goal

    def _gate_start_xy(self, job: _Job, pose: route_math.Pose, count: int) -> Tuple[float, float]:
        """Gecit manevrasi (GatePass) hattinin baslangicini verir.

        Oda kapisi gecisinde hat kapinin gercek ekseni (segmentin iki noktasi) olur; baslangic
        robotun bu eksen uzerindeki izdusumudur, boylece GatePass yanal hatayi kapiya varmadan
        duzeltir. Robottan cizilen hat kacik duran robotu kapiya capraz sokuyordu (saha
        2026-12-21). Yanal hata door_axis_max_offset_m'den buyukse (GatePass ortalama sinirini
        asar) eski davranis: hat robottan baslar.

        Args:
            job: Suren asama.
            pose: Robot konumu.
            count: Segment sayisi.

        Returns:
            (x, y) [m].
        """
        if not (route_math.is_door_entry(job.stage, job.index)
                or route_math.is_door_exit(job.stage, job.index, count)):
            return pose[0], pose[1]
        start, end = job.route[job.index], self._target_xy(job)
        length_m = math.hypot(end[0] - start[0], end[1] - start[1])
        if length_m < 1e-3:
            return pose[0], pose[1]
        ux, uy = (end[0] - start[0]) / length_m, (end[1] - start[1]) / length_m
        along_m = (pose[0] - start[0]) * ux + (pose[1] - start[1]) * uy
        offset_m = (pose[1] - start[1]) * ux - (pose[0] - start[0]) * uy
        if abs(offset_m) > self._number('door_axis_max_offset_m') or along_m >= length_m:
            self.get_logger().warn(
                f'kapi eksenine yanal uzaklik {offset_m:+.2f} m; hat robottan baslatiliyor')
            return pose[0], pose[1]
        self.get_logger().info(f'kapi ekseni izleniyor; yanal uzaklik {offset_m:+.2f} m')
        return start[0] + along_m * ux, start[1] + along_m * uy

    def _path_fallback_m(self, job: _Job, count: int) -> float:
        """Segmentte lidar sinir disiyken harita dogrusuna gecilebilecek son mesafeyi verir.

        Kapi girisinde ve kabine giriste lidar sinir disiysa durmak gerekir; kabinden cikista
        yalniz asansor kapisi gecildikten sonraki oda kisminda dogru izlenir.

        Args:
            job: Suren asama.
            count: Segment sayisi.

        Returns:
            Hedefe kalan mesafe siniri [m]; 0 kapali.
        """
        if (job.stage == route_math.STAGE_ENTER_CABIN
                or route_math.is_door_entry(job.stage, job.index)):
            return 0.0
        if job.stage == route_math.STAGE_EXIT_CABIN:
            return self._number('cabin_exit_fallback_m')
        return self._number('room_fallback_m')

    def _step_send(self, job: _Job, pose: route_math.Pose) -> None:
        """Recover hedefini gonderir.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        if not self.recover_client.server_is_ready():
            if self._now_s() - job.phase_started_s > SCAN_WAIT_S:
                self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                             'agv_recovery sunucusu hazir degil')
            return
        goal = self._build_goal(job, pose)
        job.recover_future = self.recover_client.send_goal_async(goal)
        self.get_logger().info(
            f'{job.kind} segment {job.index}: ({goal.gate_from.x:.2f}, {goal.gate_from.y:.2f}) -> '
            f'({goal.gate_to.x:.2f}, {goal.gate_to.y:.2f}) hiz {goal.gate_speed:.2f}')
        self._set_phase(job, PHASE_ACCEPT)

    def _step_accept(self, job: _Job, pose: route_math.Pose) -> None:
        """Gonderilen hedefin kabul sonucunu isler.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        if not job.recover_future.done():
            return
        handle = job.recover_future.result()
        job.recover_future = None
        if not handle.accepted:
            self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                         'agv_recovery hedefi reddetti')
            return
        job.recover_handle = handle
        job.result_future = handle.get_result_async()
        job.cancel_sent_s = None
        self.is_relaying = True
        self._set_phase(job, PHASE_RUN)

    def _step_run(self, job: _Job, pose: route_math.Pose) -> None:
        """Calisan GatePass'i izler: kabinde dip duvarda durdurur, engelde bekler, sonucu isler.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        if job.kind == KIND_GATE and job.cancel_sent_s is None:
            self._watch_front(job)
        if job.cancel_sent_s is not None and self._now_s() - job.cancel_sent_s > CANCEL_WAIT_S:
            self._finish(job, False, ElevatorRide.Result.REASON_TIMEOUT,
                         'iptal sonucu gelmedi; el ile durdurun')
            return
        if not job.result_future.done():
            return
        wrapped = job.result_future.result()
        job.recover_handle = None
        self.is_relaying = False
        self.cmd_pub.publish(Twist())
        stopped_by_clearance = job.cancel_sent_s is not None and job.cancel_kind == 'arrive'
        if job.cancel_sent_s is not None and job.cancel_kind == 'hold':
            job.cancel_kind = ''
            self._set_phase(job, PHASE_HOLD, 'BLOCKED')
            return
        if job.cancel_sent_s is not None and job.cancel_kind == 'escape':
            job.cancel_kind = ''
            job.cancel_sent_s = None
            self._start_escape(job, PHASE_SEND)
            return
        if job.kind == KIND_RETREAT:
            self._retreat_result(job, wrapped)
        elif wrapped.status == GoalStatus.STATUS_SUCCEEDED or stopped_by_clearance:
            self._segment_done(job, pose)
        elif self._is_close_in_room(job, pose):
            self.get_logger().warn(
                f'gecis takildi ({wrapped.result.message}) ama hedefe varildi sayildi')
            self._segment_done(job, pose)
        else:
            self._gate_failed(job, wrapped.result.message)

    def _is_close_in_room(self, job: _Job, pose: route_math.Pose) -> bool:
        """Oda ici parcada ya da kabin cikisinda hedefe varilmis sayilabilir mi bakar.

        Args:
            job: Suren asama.
            pose: Robot konumu.

        Returns:
            Parca varis sayilabilirse True; kapi gecisleri ve kabine giris icin False.
        """
        count = route_math.segment_count(job.route)
        if (job.stage == route_math.STAGE_ENTER_CABIN
                or route_math.is_door_entry(job.stage, job.index)
                or route_math.is_door_exit(job.stage, job.index, count)):
            return False
        return route_math.has_arrived(
            (pose[0], pose[1]), job.route[job.index][:2], self._target_xy(job),
            self._number('room_arrive_tol_m'), self._number('axis_tol_m'))

    def _watch_front(self, job: _Job) -> None:
        """Ileri GatePass surerken onu izler.

        Kabine giriste on dilimde stop_clearance_m kalinca: ondeki yuzey duz ve dik bir duvarsa
        varilmistir; degilse (insan, esya) beklenir. Her asamada govde seridinde guard_stop_m
        kalinca da beklenir (carpma). Bekleme GatePass'i iptal eder, engel kalkinca surer.

        Args:
            job: Suren asama.
        """
        side = self._escape_side(job)
        if side is not None:
            job.escape_side = side
            self._cancel_gate(job, 'escape')
            return
        if job.stage == route_math.STAGE_ENTER_CABIN:
            clearance_m = self._front_clearance_m()
            if clearance_m is not None and clearance_m <= self._number('stop_clearance_m'):
                wall = self._front_wall()
                if self._is_wall(wall):
                    self.get_logger().info(
                        f'ASANSORE VARILDI: dip duvar onde {clearance_m:.2f} m '
                        f'(duz {wall.length_m:.2f} m, aci {math.degrees(wall.angle_rad):.0f} '
                        f'derece), duruluyor')
                    self._cancel_gate(job, 'arrive')
                    return
                self._cancel_gate(job, 'hold', f'kabinde duvar olmayan engel onde '
                                  f'{clearance_m:.2f} m ({self._wall_text(wall)})')
                return
        guard_m = self._core_clearance_m()
        if (guard_m is not None and guard_m <= self._number('guard_stop_m')
                and not job.guard_override):
            self._cancel_gate(job, 'hold', f'govde onunde engel {guard_m:.2f} m')
        elif self._is_touching():
            self._cancel_gate(job, 'hold', SIDE_CONTACT)

    def _cancel_gate(self, job: _Job, kind: str, reason: str = '') -> None:
        """Gecit manevrasini (GatePass) iptal eder; sonucta varis ya da bekleme islenir.

        Args:
            job: Suren asama.
            kind: 'arrive' ya da 'hold'.
            reason: Bekleme nedeni.
        """
        if kind == 'hold':
            self.get_logger().warn(f'{reason}; durup bekleniyor')
            job.hold_reason = reason
        job.cancel_kind = kind
        job.recover_handle.cancel_goal_async()
        job.cancel_sent_s = self._now_s()

    def _step_hold(self, job: _Job, pose: route_math.Pose) -> None:
        """Engel onunde durur; engel kalkinca GatePass'i yeniden gonderir.

        Kabine giriste ondeki engel dip duvar olursa varilmis sayilir. block_wait_s icinde
        kalkmazsa normal takilma yoluna (yeniden deneme ya da asama sonu) gidilir.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        self.cmd_pub.publish(Twist())
        resume_m = self._number('guard_resume_margin_m')
        is_open = True
        if job.stage == route_math.STAGE_ENTER_CABIN:
            clearance_m = self._front_clearance_m()
            if clearance_m is not None and clearance_m <= self._number('stop_clearance_m'):
                wall = self._front_wall()
                if self._is_wall(wall):
                    self.get_logger().info(
                        f'ASANSORE VARILDI: engel kalkti, dip duvar onde {clearance_m:.2f} m')
                    self._segment_done(job, pose)
                    return
            is_open = (clearance_m is None
                       or clearance_m > self._number('stop_clearance_m') + resume_m)
        # Devam icin serit biraz genis olculur ve bosluk bir sure kesintisiz kalmalidir: seridin
        # kenarindaki kasa noktalari tarama tarama gorunup kayboluyordu (saha 2026-12-21, saniyede
        # bir dur-kalk).
        guard_m = self._core_clearance_m(self._number('guard_resume_side_margin_m'))
        if guard_m is not None and guard_m <= self._number('guard_stop_m') + resume_m:
            is_open = False
        if self._is_touching():
            is_open = False
        now_s = self._now_s()
        if not is_open:
            job.hold_clear_since_s = None
        elif job.hold_clear_since_s is None:
            job.hold_clear_since_s = now_s
        if (job.hold_clear_since_s is not None
                and now_s - job.hold_clear_since_s >= self._number('guard_resume_hold_s')):
            job.hold_clear_since_s = None
            self.get_logger().info('engel kalkti; gecise devam ediliyor')
            job.kind = KIND_GATE
            self._set_phase(job, PHASE_SEND, 'GATE_PASS')
            return
        tries = int(self.get_parameter('hold_tries_before_push').value)
        if tries <= 0 and job.stage != route_math.STAGE_ENTER_CABIN and not job.guard_override:
            # Oda icinde beklemeden dogrudan deneme (kullanici, 2026-12-22).
            self._push_through(job, f'engel beklenmeden ({job.hold_reason})')
            return
        # Yan temas cogunlukla sabit kasadir; beklemek acmaz (saha 2026-12-23).
        wait = ('contact_wait_s'
                if job.hold_reason == SIDE_CONTACT and job.stage != route_math.STAGE_ENTER_CABIN
                else 'block_wait_s')
        if now_s - job.phase_started_s > self._number(wait):
            job.hold_clear_since_s = None
            job.hold_count += 1
            if job.stage == route_math.STAGE_ENTER_CABIN or job.guard_override:
                self._gate_failed(job, f'engel kalkmadi: {job.hold_reason}')
            elif job.hold_count < tries:
                self.get_logger().warn(
                    f'engel kalkmadi ({job.hold_count}/{tries}); beklemeye devam')
                job.phase_started_s = now_s
            else:
                self._push_through(job, f'engel {tries} kez beklendi ({job.hold_reason})')

    def _push_through(self, job: _Job, why: str) -> None:
        """Oda kapisinda yan duvar/kasa engel sanilabilir: onu yok sayip yavasca dener.

        Temas korumasi ve kurtulma manevrasi acik kalir; olmazsa asama biter, onay beklenir.

        Args:
            job: Suren asama.
            why: Log icin neden.
        """
        self.get_logger().warn(f'{why}; onu engel yok sayilip yavasca denenecek')
        job.guard_override = True
        job.kind = KIND_GATE
        self._set_phase(job, PHASE_SEND, 'GATE_PASS')

    def _front_wall(self) -> Optional[door_align.Wall]:
        """Govde seridindeki en yakin yuzeyin dogru uydurmasini verir.

        Returns:
            Uydurma; tarama ya da nokta yoksa None.
        """
        points = self._scan_points()
        if points is None:
            return None
        return door_align.front_wall(
            points, self._number('guard_half_width_m'), self._front_edge_m(),
            self._number('wall_depth_band_m'), int(self.get_parameter('front_nearest_rank').value))

    def _is_wall(self, wall: Optional[door_align.Wall]) -> bool:
        """Uydurmanin kabin dip duvari sayilip sayilmayacagini verir.

        Args:
            wall: Uydurma.

        Returns:
            Duvarsa True.
        """
        return door_align.is_wall(wall, self._number('wall_min_length_m'),
                                  self._number('wall_max_rms_m'),
                                  math.radians(self._number('wall_max_angle_deg')))

    @staticmethod
    def _wall_text(wall: Optional[door_align.Wall]) -> str:
        """Gunluk icin uydurma ozeti.

        Args:
            wall: Uydurma.

        Returns:
            Metin.
        """
        if wall is None:
            return 'yuzey olculemedi'
        return (f'duz {wall.length_m:.2f} m, aci {math.degrees(wall.angle_rad):.0f} derece, '
                f'sapma {wall.rms_m * 100:.1f} cm')

    def _front_edge_m(self) -> float:
        """Govde on kenarinin base_link'e uzakligini verir [m]."""
        return self._number('lidar_x_m') + self._number('lidar_to_front_edge_m')

    def _guard_clearance_m(self, widen_m: float = 0.0) -> Optional[float]:
        """Govde seridinde on kenardan ilk engele mesafeyi verir.

        Args:
            widen_m: Seridin her yana genisletilecegi pay [m] (devam karari icin).

        Returns:
            Mesafe [m]; tarama yoksa ya da seritte engel yoksa None.
        """
        points = self._scan_points()
        if points is None:
            return None
        return door_align.corridor_clearance_m(
            points, self._number('guard_half_width_m') + widen_m, self._front_edge_m(),
            int(self.get_parameter('front_nearest_rank').value))

    def _core_clearance_m(self, widen_m: float = 0.0) -> Optional[float]:
        """Orta (durduran) seritte on kenardan ilk engele mesafeyi verir.

        Args:
            widen_m: Seridin her yana genisletilecegi pay [m].

        Returns:
            Mesafe [m]; tarama yoksa ya da seritte engel yoksa None.
        """
        return self._guard_clearance_m(widen_m + self._number('guard_core_half_width_m')
                                       - self._number('guard_half_width_m'))

    def _guard_speed_mps(self, max_mps: float) -> float:
        """Govde onundeki bosluga gore ilerleme hiz tavanini verir.

        Args:
            max_mps: Tavan [m/s].

        Returns:
            Hiz tavani [m/s]; tarama yoksa 0 (kor ilerlenmez).
        """
        if self._fresh_scan() is None:
            return 0.0
        return self._speed_for_clearance(max_mps)

    def _contacts(self) -> Tuple[Optional[float], Optional[float]]:
        """Govdeye degen ya da degmek uzere olan seylerin yanal konumunu verir.

        Returns:
            (on kosede, govde yaninda) ortalama y [m]; yoksa None. Govde yaninda temas, robotun
            gecide girdigini gosterir.
        """
        points = self._scan_points()
        if points is None:
            return None, None
        edge_m = self._front_edge_m()
        stop_m = self._number('guard_contact_stop_m')
        rank = int(self.get_parameter('front_nearest_rank').value)
        front = door_align.contact_y(points, self._number('guard_contact_half_width_m'),
                                     edge_m - stop_m, edge_m + stop_m, rank)
        side = door_align.contact_y(points, self._number('guard_rub_half_width_m'),
                                    -self._number('pivot_self_half_m'), edge_m - stop_m, rank)
        return front, side

    def _is_touching(self) -> bool:
        """Govde on kosesi ya da yani bir seye degmek uzere mi."""
        return any(y_m is not None for y_m in self._contacts())

    def _escape_side(self, job: _Job) -> Optional[float]:
        """Manevrayla kurtulunacak yan temasi verir.

        Onun ortasindaki engel (kapanan kapi, insan) manevrayla asilmaz, beklenir.

        Args:
            job: Suren asama.

        Returns:
            +1 solda, -1 sagda; yan temas yoksa ya da hak bittiyse None.
        """
        front_y, side_y = self._contacts()
        y_m = side_y if side_y is not None else front_y
        if (y_m is None or abs(y_m) < self._number('guard_core_half_width_m')
                or job.escapes >= int(self.get_parameter('escape_max_count').value)):
            return None
        job.escape_inside = side_y is not None
        return math.copysign(1.0, y_m)

    def _start_escape(self, job: _Job, return_phase: str) -> None:
        """Kurtulma manevrasini baslatir: duz geri, burnu engelden cevir, ilerle.

        Args:
            job: Suren asama.
            return_phase: Manevradan sonra donulecek evre.
        """
        self.is_relaying = False
        self.cmd_pub.publish(Twist())
        position = self._odom_xy()
        yaw_rad = self._odom_yaw_rad()
        if position is None or yaw_rad is None:
            self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                         'yan temas; odom olmadan manevra yapilamaz')
            return
        job.escapes += 1
        job.escape_return = return_phase
        job.escape_state = 'back'
        job.escape_from = position
        job.escape_yaw_rad = yaw_rad
        self.get_logger().warn(
            f'{"solda" if job.escape_side > 0 else "sagda"} temas: geri gelip burun '
            f'ters yone cevrilecek ({job.escapes})')
        self._set_phase(job, PHASE_ESCAPE, 'ESCAPE')

    def _step_escape(self, job: _Job, pose: route_math.Pose) -> None:
        """Kurtulma manevrasini yurutur.

        Geri gidis az once gecilen yoldur (arka lidar kor). Ileride onde engel ya da yeni temas
        olursa ilerleme biter; surus evresi karar verir.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        position = self._odom_xy()
        yaw_rad = self._odom_yaw_rad()
        prefix = 'escape_inside_' if job.escape_inside else 'escape_'
        back_m = self._number(prefix + 'back_m')
        turn_rad = self._number(prefix + 'turn_rad')
        speed_mps = self._number('escape_speed_mps')
        is_timed_out = self._now_s() - job.phase_started_s > 2.0 * back_m / speed_mps + 2.0
        moved_m = 0.0 if position is None else math.dist(position, job.escape_from)
        command = Twist()
        if job.escape_state == 'back':
            # Once duz geri: donerek geri gidilirse govde once engele dogru kayar.
            if moved_m < back_m and not is_timed_out and position is not None:
                command.linear.x = -speed_mps
                self.cmd_pub.publish(command)
                return
            self.cmd_pub.publish(command)
            job.escape_state = 'turn'
            job.phase_started_s = self._now_s()
            return
        if job.escape_state == 'turn':
            turned_rad = turn_rad if yaw_rad is None else abs(
                route_math.wrap_angle_rad(yaw_rad - job.escape_yaw_rad))
            rate_rad_s = self._number('pivot_min_rad_s')
            if (turned_rad < turn_rad
                    and self._now_s() - job.phase_started_s < 2.0 * turn_rad / rate_rad_s + 2.0):
                # Temas soldaysa burun saga (negatif) cevrilir.
                command.angular.z = -job.escape_side * rate_rad_s
                self.cmd_pub.publish(command)
                return
            self.cmd_pub.publish(command)
            job.escape_state = 'forward'
            job.escape_from = position or job.escape_from
            job.phase_started_s = self._now_s()
            return
        core_m = self._core_clearance_m()
        is_blocked = self._is_touching() or (
            core_m is not None and core_m <= self._number('guard_stop_m'))
        if moved_m < back_m and not is_blocked and not is_timed_out and position is not None:
            command.linear.x = speed_mps
            self.cmd_pub.publish(command)
            return
        self.cmd_pub.publish(command)
        job.stall_from = position or job.stall_from
        job.stall_since_s = self._now_s()
        job.shift_prev = None
        job.kind = KIND_GATE
        self._set_phase(job, job.escape_return,
                        'GATE_PASS' if job.escape_return == PHASE_SEND else 'LIDAR_EXIT_TURN')

    def _speed_for_clearance(self, max_mps: float) -> float:
        """Iki seride gore hiz: orta seritte engel durdurur, kenardaki yavaslatir, degecekse durur.

        Args:
            max_mps: Tavan [m/s].

        Returns:
            Hiz tavani [m/s].
        """
        if self._is_touching():
            return 0.0
        side_mps = cabin_exit.guard_speed_mps(
            self._guard_clearance_m(), self._number('guard_stop_m'),
            self._number('guard_speed_gain'), self._number('guard_min_speed_mps'), max_mps)
        core_mps = cabin_exit.guard_speed_mps(
            self._core_clearance_m(), self._number('guard_stop_m'),
            self._number('guard_speed_gain'), self._number('guard_min_speed_mps'), max_mps)
        return min(core_mps, max(side_mps, min(max_mps, self._number('guard_min_speed_mps'))))

    def _segment_done(self, job: _Job, pose: route_math.Pose) -> None:
        """Segment bitince eksen kontrolunu yapar ve sonrakine gecer.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        end_index = job.index + 1
        if end_index in job.axis_check:
            offset_m = route_math.axis_lateral_m(job.route[end_index], (pose[0], pose[1]))
            if offset_m > self._number('axis_tol_m'):
                self._finish(job, False, ElevatorRide.Result.REASON_AXIS_OFF,
                             f'robot eksene oturmadi (yanal sapma {offset_m:.2f} m)')
                return
            self.get_logger().info(f'eksene oturuldu, yanal sapma {offset_m:.2f} m')
        job.index = end_index
        job.attempts = 0
        job.escapes = 0
        job.hold_count = 0
        job.guard_override = False
        if job.stage == route_math.STAGE_ENTER_CABIN:
            # Kabindeki yer odom ile hatirlanir: cikista AMCL'e guvenilmez.
            self.cabin_odom_xy = self._odom_xy()
            if self._number('cabin_turn_after_enter_rad') != 0.0:
                self._set_phase(job, PHASE_TURN, 'CABIN_TURN')
                return
            self._finish(job, True, ElevatorRide.Result.REASON_OK, 'kabine girildi')
            return
        if (job.stage == route_math.STAGE_TO_FRONT
                and job.index >= route_math.segment_count(job.route)
                and self._turn_after(job.stage)[0] != 0.0):
            self._set_phase(job, PHASE_TURN, 'FRONT_TURN')
            return
        self._set_phase(job, PHASE_START)

    def _gate_failed(self, job: _Job, message: str) -> None:
        """Isler: takilan GatePass'i onay istemeden yeniden dener, hak bitince asamayi bitirir.

        Kapi girisinde once geri cekilir; diger oda parcalarinda ve kabin cikisinda robot
        bulundugu yerden yeniden hizalanir. Kabine giris yeniden denenmez (kapi kapaniyor
        olabilir, karar operatorundur).

        Args:
            job: Suren asama.
            message: GatePass sonuc mesaji.
        """
        job.attempts += 1
        is_entry = route_math.is_door_entry(job.stage, job.index)
        retries = int(self.get_parameter('gate_auto_retries').value)
        if (not is_entry and job.stage != route_math.STAGE_ENTER_CABIN
                and job.attempts <= retries):
            self.get_logger().warn(
                f'segment {job.index} takildi ({message}); yeniden hizalanip denenecek '
                f'({job.attempts}/{retries})')
            self._set_phase(job, PHASE_RETRY, 'RETRY')
            return
        if not (is_entry
                and job.attempts < int(self.get_parameter('door_max_attempts').value)):
            self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                         f'segment {job.index} gecisi basarisiz: {message}')
            return
        self.get_logger().warn(
            f'oda kapisi gecisi takildi ({message}); yavasca geri cekilip yeniden denenecek '
            f'({job.attempts}/{self.get_parameter("door_max_attempts").value})')
        job.kind = KIND_RETREAT
        self._set_phase(job, PHASE_SEND, 'RETREAT')

    def _step_retry(self, job: _Job, pose: route_math.Pose) -> None:
        """Takilan parcayi yeniden baslatmadan once robotun durmasini bekler.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        self.cmd_pub.publish(Twist())
        if self._now_s() - job.phase_started_s >= self._number('gate_retry_wait_s'):
            self._set_phase(job, PHASE_START)

    def _retreat_result(self, job: _Job, wrapped) -> None:
        """Geri cekilme bitince segmenti yeniden baslatir ya da asamayi bitirir.

        Args:
            job: Suren asama.
            wrapped: Action sonucu.
        """
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            self._finish(job, False, ElevatorRide.Result.REASON_GATE_FAILED,
                         f'geri cekilme basarisiz: {wrapped.result.message}')
            return
        job.kind = KIND_GATE
        if job.is_backing_out:
            job.is_backing_out = False
            job.is_lidar_exit_done = True
            self.get_logger().info('asansor onune geri cekildi')
            job.index = route_math.segment_count(job.route)
            self._set_phase(job, PHASE_START)
            return
        self._set_phase(job, PHASE_START)

    def shut_down(self) -> None:
        """Kapanirken suren hedefi iptal eder ve sifir komut yayinlar."""
        self.recorder.close()
        if not rclpy.ok():
            return
        job = self.job
        if job is not None and job.recover_handle is not None:
            job.recover_handle.cancel_goal_async()
        try:
            for _ in range(STOP_PUBLISH_COUNT):
                self.cmd_pub.publish(Twist())
        except RCLError:
            pass   # baglam kapanirken (SIGINT) yayin yapilamaz; zararsiz


def _pose_tuple(pose: Pose) -> route_math.Pose:
    """geometry_msgs/Pose'tan (x, y, yaw) uretir.

    Args:
        pose: Poz; yalniz z etrafindaki donus kullanilir.

    Returns:
        (x, y, yaw) [m, m, rad].
    """
    return (pose.position.x, pose.position.y,
            2.0 * math.atan2(pose.orientation.z, pose.orientation.w))


def main(args: Optional[List[str]] = None) -> None:
    """Dugumu baslatir ve Ctrl+C gelene kadar calistirir.

    Args:
        args: Komut satiri argumanlari; None ise sys.argv.
    """
    rclpy.init(args=args)
    node = ElevatorExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shut_down()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
