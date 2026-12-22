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

"""Asansore binis senaryosu: disaridan komut gerektirmeden bastan sona yurur.

Akis (agv_manager acik ve IDLE iken, baslatilinca kendiliginden):
1. Asansor odasi onune normal surus (agv_manager, navigate_to_pose).
2. Oda kapisindan agv_recovery GatePass ile lidarla ortalanarak duz gecis.
3. Asansor onune normal surus (agv_manager).
4. Asansor kapisindan GatePass ile lidarla ortalanarak girip, onde stop_clearance_m kalinca
   manevrayi iptal ederek durma.

scenario:=exit_room ile calisinca binis yerine on odadan cikilir (robot asansor onunde ya da odanin
icinde olmali): odanin icinde kapiya bakan bir noktaya normal surus, sonra kapidan disari GatePass.
Global costmap'te kapi footprint'e dar kaldigindan oda disina planlayici yol bulamaz; kapi gecisi
yine GatePass'tir.

Haritada gecit bolgesi tanimli olmadigindan GatePass manager araciligiyla degil, bu dugumden
dogrudan istenir; monitor profilini de bu dugum RECOVERY'ye alir ve bitince NAV'a doner.

Kullanici karari (2026-12-02: monitor ve PLC calismasa da olur, surtme riski kabul, govde 60x60):
kapi aralikta monitor robotu durdurdugu icin gecit adimlarinda agv_recovery komutlari monitor
atlanarak twist_mux'a /cmd_vel_gate ile verilir (oncelik 20, monitorun 10'undan yuksek, kolun
100'unden dusuk). Hiz tavani burada uygulanir; ilerlemeyi yalniz GatePass'in lidar ortalamasi
yonlendirir. Gecit adimi bitince aktarma kapanir.
"""

import math
from typing import List, Optional

from action_msgs.msg import GoalStatus
from agv_manager.core.elevator_approach import front_clearance_m
from agv_nav_msgs.action import Recover
from agv_nav_msgs.msg import ManagerState
from agv_nav_msgs.srv import SetMonitorProfile
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformListener

WAIT_READY = 'WAIT_READY'
NAV_ROOM = 'NAV_ROOM'
PASS_ROOM_DOOR = 'PASS_ROOM_DOOR'
RETREAT_ROOM = 'RETREAT_ROOM'
NAV_ELEVATOR = 'NAV_ELEVATOR'
NAV_INSIDE = 'NAV_INSIDE'
PASS_OUT = 'PASS_OUT'
PIVOT_OUT = 'PIVOT_OUT'
GO_ELEVATOR = 'GO_ELEVATOR'
EXIT_MID = 'EXIT_MID'
ENTER_ELEVATOR = 'ENTER_ELEVATOR'
DONE = 'DONE'
FAILED = 'FAILED'
NAV_STEPS = (NAV_ROOM, NAV_ELEVATOR, NAV_INSIDE)
NAV_POSE_PARAMS = {NAV_ROOM: 'room_door_pose', NAV_ELEVATOR: 'elevator_front_pose',
                   NAV_INSIDE: 'room_door_pose'}
NEXT_AFTER_NAV = {NAV_ROOM: PASS_ROOM_DOOR, NAV_ELEVATOR: ENTER_ELEVATOR, NAV_INSIDE: PASS_OUT}
GATE_STEPS = (PASS_ROOM_DOOR, RETREAT_ROOM, ENTER_ELEVATOR, PASS_OUT, GO_ELEVATOR, EXIT_MID)
PIVOT_STEPS = GATE_STEPS + (PIVOT_OUT,)
POSE_LENGTH = 3
STOP_PUBLISH_COUNT = 10
LOG_PERIOD_S = 10.0
CANCEL_WAIT_S = 3.0
PROFILE_WAIT_S = 3.0


class ElevatorScenario(Node):
    """Asansor odasi, oda kapisi, asansor onu ve kabin adimlarini sirayla yurutur."""

    def __init__(self) -> None:
        """Parametreleri okur, arayuzleri kurar ve zamanlayiciyi baslatir."""
        super().__init__('elevator_scenario')
        self._declare_parameters()
        self.step = WAIT_READY
        self.step_started_s = self._now_s()
        self.stop_sent = 0
        self.last_log_s = 0.0
        self.manager_state: Optional[ManagerState] = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scan: Optional[LaserScan] = None
        self.scan_stamp_s = 0.0
        self.gate_profile_on = False
        self.is_relaying = False
        self.room_attempts = 0
        self._reset_step_state()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ManagerState, self._text('state_topic'), self._on_state, latched)
        self.create_subscription(LaserScan, self._text('scan_topic'), self._on_scan,
                                 qos_profile_sensor_data)
        self.plc_field_pub = self.create_publisher(String, self._text('plc_field_mode_topic'), 10)
        self.last_pivot_pub_s = -1e9
        self.cmd_pub = self.create_publisher(Twist, self._text('cmd_vel_topic'), 10)
        self.create_subscription(
            Twist, self._text('recovery_cmd_topic'), self._on_recovery_cmd, 10)
        self.navigate_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.recover_client = ActionClient(self, Recover, '/agv_recovery/recover')
        self.profile_client = self.create_client(
            SetMonitorProfile, '/agv_collision_monitor/set_profile')
        self.create_timer(1.0 / self._number('control_rate_hz'), self._on_timer)
        self.get_logger().info(
            f'asansor senaryosu hazir: {self._number("start_delay_s"):.0f} s sonra, manager '
            'IDLE olunca baslar; motor suruldugunde e-stop elde olmali')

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
        """Hedef, zamanlama, yaklasma ve konu parametrelerini tanimlar."""
        self._declare('room_door_pose', [0.0], 'Asansor odasi onu [x, y, yaw], map cercevesi')
        self._declare('elevator_front_pose', [0.0], 'Asansor onu [x, y, yaw], map cercevesi')
        self._declare('scenario', 'board', 'board; exit_room: cik; round_trip: gir, don, cik')
        self._declare('exit_skip_nav', 1.0, 'Cikista nav atlanir (1) ya da yapilir (0)')
        self._declare('plc_field_mode_topic', '/plc/field_mode', 'plc_driver alan modu istegi')
        self._declare('plc_pivot_enabled', 1.0, 'Gecitte PLC pivot (1) ya da yok (0)')
        self._declare('exit_axis_tol_m', 0.15, 'Ara noktada eksene azami yanal sapma [m]')
        self._declare('pivot_max_rad_s', 0.3, 'Cikis oncesi donus azami aci hizi [rad/s]')
        self._declare('pivot_min_rad_s', 0.1, 'Cikis oncesi donus asgari aci hizi [rad/s]')
        self._declare('pivot_tolerance_rad', 0.08, 'Donus bitis toleransi [rad]')
        self._declare('pivot_timeout_s', 40.0, 'Donus azami suresi [s]')
        self._declare('exit_inside_m', 1.8, 'Cikista kapiya bakan nokta, kapi noktasindan ice [m]')
        self._declare('exit_outside_m', 1.0, 'Cikista gecisin bitecegi nokta, disa [m]')
        self._declare('room_door_back_m', 0.6, 'Oda kapisi hedefi bu kadar geriye alinir [m]')
        self._declare('elevator_back_m', 0.0, 'Asansor onu hedefi bu kadar geriye alinir [m]')
        self._declare('room_door_pass_m', 1.2, 'Oda kapisi gecisinde yol ekseninde gidilecek [m]')
        self._declare('room_door_max_attempts', 3, 'Oda kapisi gecisi en fazla kac kez denenir')
        self._declare('room_door_retry_speed_mps', 0.12, 'Yeniden deneme hizi [m/s]')
        self._declare('retreat_speed_mps', 0.10, 'Takilma sonrasi geri cekilme hizi [m/s]')
        self._declare('room_door_speed_mps', 0.0, 'Oda kapisi gecis hizi [m/s]; 0 = recovery.yaml')
        self._declare('elevator_max_travel_m', 3.0, 'Kabine giriste en uzak hedef noktasi [m]')
        self._declare('elevator_speed_mps', 0.12, 'Kabine giris hizi [m/s]')
        self._declare('stop_clearance_m', 0.40, 'Kabinde onde birakilacak mesafe [m]')
        self._declare('start_delay_s', 3.0, 'Acilistan ilk hedefe kadar bekleme [s]')
        self._declare('ready_timeout_s', 300.0, 'Manager IDLE olana kadar en uzun bekleme [s]')
        self._declare('goal_retry_s', 2.0, 'Reddedilen hedefi yeniden deneme araligi [s]')
        self._declare('goal_timeout_s', 600.0, 'Bir surus hedefi icin en uzun sure [s]')
        self._declare('settle_s', 1.5, 'Surus hedefi bitince durup bekleme [s]')
        self._declare('front_half_angle_deg', 15.0, 'On mesafe dilimi yarim acisi [derece]')
        self._declare('front_nearest_rank', 3, 'On mesafe icin alinan en yakin nokta sirasi')
        self._declare('lidar_to_front_edge_m', 0.05,
                      'Lidardan govdenin on kenarina uzaklik [m]; govde 0.30 - lidar 0.25')
        self._declare('scan_timeout_s', 0.3, 'Tarama bundan yasliysa mesafe olculemez [s]')
        self._declare('control_rate_hz', 20.0, 'Denetim dongusu [Hz]')
        self._declare('state_topic', '/agv_manager/state', 'ManagerState konusu')
        self._declare('scan_topic', '/scan', 'LaserScan konusu')
        self._declare('cmd_vel_topic', '/cmd_vel_gate', 'Monitoru atlayan twist_mux girdisi')
        self._declare('recovery_cmd_topic', '/cmd_vel_recovery', 'agv_recovery komut konusu')
        self._declare('relay_max_linear_mps', 0.20, 'Aktarilan komutun dogrusal hiz tavani [m/s]')
        self._declare('relay_max_angular_rad_s', 0.30, 'Aktarilan komut donme hizi tavani [rad/s]')

    # ---------------------------------------------------------------- girdiler

    def _now_s(self) -> float:
        """Saat degerini saniye olarak verir.

        Returns:
            Dugum saati [s].
        """
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, message: ManagerState) -> None:
        """Saklar: son manager durumu.

        Args:
            message: Manager durumu.
        """
        self.manager_state = message

    def _on_scan(self, message: LaserScan) -> None:
        """Son taramayi ve geldigi zamani saklar.

        Args:
            message: Lidar taramasi.
        """
        self.scan = message
        self.scan_stamp_s = self._now_s()

    def _on_recovery_cmd(self, message: Twist) -> None:
        """Gecit adiminda agv_recovery komutunu tavanlayip monitoru atlayarak yayinlar.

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
        self.cmd_pub.publish(command)

    # ---------------------------------------------------------------- durum makinesi

    def _reset_step_state(self) -> None:
        """Adima ozgu action ve zamanlayici durumunu sifirlar."""
        self.goal_future = None
        self.goal_handle = None
        self.result_future = None
        self.profile_future = None
        self.goal_sent_s = 0.0
        self.last_goal_try_s = 0.0
        self.settled_since_s: Optional[float] = None
        self.cancel_sent_s: Optional[float] = None

    def _refresh_plc_pivot(self) -> None:
        """Gecit adimlarinda PLC'yi pivot modunda tutar (1 Hz yenileme); bitince normale alir."""
        if self._number('plc_pivot_enabled') < 0.5:
            return
        now_s = self._now_s()
        if self.step in PIVOT_STEPS:
            if now_s - self.last_pivot_pub_s >= 1.0:
                self.last_pivot_pub_s = now_s
                self.plc_field_pub.publish(String(data='pivot'))
        elif self.last_pivot_pub_s > -1e8 and self.step in (DONE, FAILED, NAV_ELEVATOR):
            self.last_pivot_pub_s = -1e9
            self.plc_field_pub.publish(String(data='normal'))

    def _on_timer(self) -> None:
        """Gecerli adimi bir kez isletir."""
        self._refresh_plc_pivot()
        if self.step == WAIT_READY:
            self._wait_ready()
        elif self.step in NAV_STEPS:
            self._run_nav_step()
        elif self.step in GATE_STEPS:
            self._run_gate_step()
        elif self.step == PIVOT_OUT:
            self._run_pivot()
        else:
            self._finish()

    def _set_step(self, step: str) -> None:
        """Adimi degistirir ve adim durumunu sifirlar.

        Args:
            step: Yeni adim.
        """
        self.get_logger().info(f'adim: {self.step} -> {step}')
        self.step = step
        self.step_started_s = self._now_s()
        self.stop_sent = 0
        self.is_relaying = step in GATE_STEPS
        self._reset_step_state()

    def _fail(self, reason: str) -> None:
        """Senaryoyu hata ile bitirir; surus hedefini manager yonetir, burada yalniz durulur.

        Args:
            reason: ASCII Turkce neden.
        """
        self.get_logger().error(f'senaryo durdu: {reason}')
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self._set_step(FAILED)

    def _log_waiting(self, text: str) -> None:
        """Beklerken en fazla LOG_PERIOD_S'de bir ne beklendigini yazar.

        Args:
            text: Beklenen sey.
        """
        now_s = self._now_s()
        if now_s - self.last_log_s >= LOG_PERIOD_S:
            self.last_log_s = now_s
            self.get_logger().info(text)

    def _is_manager_idle(self) -> bool:
        """Soyler: manager hedef bekliyor ve gorev yok mu.

        Returns:
            IDLE ve gorev yoksa ya da bitmisse True.
        """
        state = self.manager_state
        if state is None or state.mode != ManagerState.MODE_IDLE:
            return False
        return state.task_state in (ManagerState.TASK_NONE, ManagerState.TASK_DONE,
                                    ManagerState.TASK_FAILED)

    def _is_settled(self) -> bool:
        """Soyler: manager IDLE ve settle_s kadar oturdu mu.

        Returns:
            Oturduysa True.
        """
        now_s = self._now_s()
        if not self._is_manager_idle():
            self.settled_since_s = None
            return False
        if self.settled_since_s is None:
            self.settled_since_s = now_s
        return now_s - self.settled_since_s >= self._number('settle_s')

    def _wait_ready(self) -> None:
        """Gecikme ve manager hazir olana kadar bekler, sonra ilk hedefe gecer."""
        elapsed_s = self._now_s() - self.step_started_s
        if elapsed_s > self._number('ready_timeout_s'):
            self._fail('manager hazir olmadi (IDLE degil): poz verildi mi, gruplar acildi mi')
            return
        if elapsed_s < self._number('start_delay_s'):
            return
        servers_ready = (self.navigate_client.server_is_ready()
                         and self.recover_client.server_is_ready())
        if not self._is_manager_idle() or not servers_ready:
            message = self.manager_state.message if self.manager_state else 'durum yok'
            self._log_waiting(f'manager ve action sunuculari bekleniyor: {message}')
            return
        first = NAV_ROOM
        if self._text('scenario') == 'exit_room':
            first = PASS_OUT if self._number('exit_skip_nav') > 0.5 else NAV_INSIDE
        self._set_step(first)

    # ---------------------------------------------------------------- hedef pozlari

    def _pose_values(self, name: str) -> Optional[List[float]]:
        """Poz parametresini [x, y, yaw] olarak verir.

        Args:
            name: Parametre adi.

        Returns:
            Uc deger; tanimsizsa None.
        """
        values = list(self.get_parameter(name).value)
        return values if len(values) == POSE_LENGTH else None

    def _staged_values(self, name: str) -> Optional[List[float]]:
        """Hedef noktayi kapidan *_back_m kadar geriye (yon eksenine ters) alir.

        Robot kapi kasasina varmadan once yanal hatasini duzeltebilsin diye kapiya kosu mesafesi
        birakilir; monitorun on payi (0.35 m) kapi kasasini zaten sinirda gorur.

        Args:
            name: room_door_pose ya da elevator_front_pose.

        Returns:
            [x, y, yaw]; tanimsizsa None.
        """
        values = self._pose_values(name)
        if values is None:
            return None
        back_m = self._number('room_door_back_m' if name == 'room_door_pose'
                              else 'elevator_back_m')
        return [values[0] - back_m * math.cos(values[2]),
                values[1] - back_m * math.sin(values[2]), values[2]]

    def _inside_values(self) -> Optional[List[float]]:
        """Cikis icin oda icinde, kapiya (disari) bakan noktayi verir.

        Nokta kapi noktasindan yol ekseni boyunca exit_inside_m iceridedir; boylece GatePass'e
        giristeki gibi kapiya kadar kosu yolu kalir.

        Returns:
            [x, y, yaw]; kapi noktasi tanimsizsa None.
        """
        values = self._pose_values('room_door_pose')
        if values is None:
            return None
        inside_m = self._number('exit_inside_m')
        yaw_out = math.atan2(-math.sin(values[2]), -math.cos(values[2]))
        return [values[0] + inside_m * math.cos(values[2]),
                values[1] + inside_m * math.sin(values[2]), yaw_out]

    def _stamped_pose(self, values: List[float]) -> PoseStamped:
        """Uretir: map cercevesinde PoseStamped.

        Args:
            values: [x, y, yaw] (m, m, rad).

        Returns:
            Poz.
        """
        pose = PoseStamped(header=Header(frame_id='map'))
        pose.pose.position.x, pose.pose.position.y = values[0], values[1]
        pose.pose.orientation.z = math.sin(values[2] / 2.0)
        pose.pose.orientation.w = math.cos(values[2] / 2.0)
        return pose

    # ---------------------------------------------------------------- surus adimlari

    def _run_nav_step(self) -> None:
        """Surus hedefini gonderir, sonucunu bekler ve bitince bir sonraki adima gecer."""
        name = NAV_POSE_PARAMS[self.step]
        if self.goal_handle is None:
            self._try_send_nav_goal(name)
            return
        if self._now_s() - self.goal_sent_s > self._number('goal_timeout_s'):
            self._fail(f'{name} suresi doldu')
            return
        if not self.result_future.done():
            return
        status = self.result_future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.goal_handle = None
            self._fail(f'{name} basarisiz (durum {status}); manager mesaji: '
                       f'{self.manager_state.message if self.manager_state else ""}')
            return
        if self._is_settled():
            self._set_step(NEXT_AFTER_NAV[self.step])

    def _try_send_nav_goal(self, name: str) -> None:
        """Surus hedefini gonderir; reddedilirse goal_retry_s sonra yeniden dener.

        Args:
            name: Poz parametresinin adi.
        """
        now_s = self._now_s()
        if now_s - self.step_started_s > self._number('ready_timeout_s'):
            self._fail(f'{name} kabul edilmedi')
            return
        if self.goal_future is not None:
            self._check_nav_acceptance(name)
            return
        if now_s - self.last_goal_try_s < self._number('goal_retry_s'):
            return
        self.last_goal_try_s = now_s
        values = self._inside_values() if self.step == NAV_INSIDE else self._staged_values(name)
        if values is None:
            self._fail(f'{name} tanimsiz: [x, y, yaw] gerekir')
            return
        goal = NavigateToPose.Goal()
        goal.pose = self._stamped_pose(values)
        self.goal_future = self.navigate_client.send_goal_async(goal)
        self.get_logger().info(f'{name} gonderildi: x={values[0]:.2f} y={values[1]:.2f}')

    def _check_nav_acceptance(self, name: str) -> None:
        """Gonderilen surus hedefinin kabul sonucunu isler.

        Args:
            name: Poz parametresinin adi.
        """
        if not self.goal_future.done():
            return
        handle = self.goal_future.result()
        self.goal_future = None
        if not handle.accepted:
            self.get_logger().warn(f'{name} reddedildi, yeniden denenecek')
            return
        self.goal_handle = handle
        self.goal_sent_s = self._now_s()
        self.result_future = handle.get_result_async()

    # ---------------------------------------------------------------- gecit adimlari

    def _set_monitor_profile(self, profile: int) -> None:
        """Monitor profilini ister; servis hazir degilse uyarir.

        Args:
            profile: SetMonitorProfile.Request.PROFILE_* degeri.
        """
        if not self.profile_client.service_is_ready():
            self.get_logger().warn('monitor profil servisi hazir degil')
            return
        self.profile_future = self.profile_client.call_async(
            SetMonitorProfile.Request(profile=profile))
        self.gate_profile_on = profile == SetMonitorProfile.Request.PROFILE_RECOVERY

    def _robot_xy(self) -> Optional[tuple]:
        """Robotun map cercevesindeki konumunu TF'ten okur.

        Returns:
            (x, y) [m]; TF yoksa None.
        """
        try:
            translation = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time()).transform.translation
        except Exception as error:  # noqa: B902 - TF hatasi yedek noktaya dusurur
            self.get_logger().warn(f'robot pozu okunamadi: {error}')
            return None
        return translation.x, translation.y

    def _exit_mid_xy(self) -> Optional[tuple]:
        """Cikis ara noktasi: kapi ekseninde, girisin bittigi (room_door_pass_m) nokta.

        Returns:
            (x, y) [m]; kapi noktasi tanimsizsa None.
        """
        values = self._pose_values('room_door_pose')
        if values is None:
            return None
        far = self._number('room_door_pass_m')
        return values[0] + far * math.cos(values[2]), values[1] + far * math.sin(values[2])

    def _axis_offset_m(self, robot_xy: tuple) -> Optional[float]:
        """Robotun kapi eksenine yanal uzakligi.

        Args:
            robot_xy: Robot konumu (x, y).

        Returns:
            Mutlak yanal uzaklik [m]; kapi noktasi tanimsizsa None.
        """
        values = self._pose_values('room_door_pose')
        if values is None:
            return None
        dx, dy = robot_xy[0] - values[0], robot_xy[1] - values[1]
        return abs(math.cos(values[2]) * dy - math.sin(values[2]) * dx)

    def _exit_mid_goal(self) -> Optional[Recover.Goal]:
        """Robotun yerinden cikis ara noktasina duz GatePass hedefini kurar.

        Returns:
            Hedef; robot konumu ya da kapi noktasi yoksa None.
        """
        robot_xy = self._robot_xy()
        mid = self._exit_mid_xy()
        if robot_xy is None or mid is None:
            return None
        goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_PASS)
        goal.gate_from.x, goal.gate_from.y = robot_xy
        goal.gate_to.x, goal.gate_to.y = mid
        goal.gate_speed = float(self._number('room_door_speed_mps'))
        self.get_logger().info(
            f'cikis ara hatti: ({robot_xy[0]:.2f}, {robot_xy[1]:.2f}) -> '
            f'({mid[0]:.2f}, {mid[1]:.2f})')
        return goal

    def _elevator_front_goal(self) -> Optional[Recover.Goal]:
        """Oda kapisindan sonra asansor onune robotun yerinden duz GatePass hedefini kurar.

        Returns:
            Hedef; poz ya da robot konumu yoksa None.
        """
        values = self._pose_values('elevator_front_pose')
        robot_xy = self._robot_xy()
        if values is None or robot_xy is None:
            return None
        goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_PASS)
        goal.gate_from.x, goal.gate_from.y = robot_xy
        goal.gate_to.x, goal.gate_to.y = values[0], values[1]
        goal.gate_speed = float(self._number('room_door_speed_mps'))
        self.get_logger().info(
            f'asansor onu hatti: ({robot_xy[0]:.2f}, {robot_xy[1]:.2f}) -> '
            f'({values[0]:.2f}, {values[1]:.2f})')
        return goal

    def _exit_goal(self) -> Optional[Recover.Goal]:
        """Odadan cikis GatePass hedefini kurar: ictenki noktadan kapinin disina duz hat.

        Returns:
            Hedef; kapi noktasi tanimsizsa None.
        """
        values = self._pose_values('room_door_pose')
        inside = self._inside_values()
        if values is None or inside is None:
            return None
        outside_m = self._number('exit_outside_m')
        goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_PASS)
        # Hat robotun gercek konumundan baslar: nav hedefi toleransi (0.15 m) ve dolasma yuzunden
        # robot nominal noktadan >0.25 m yanda kalabilir ve GatePass ilk adimda iptal eder.
        robot_xy = self._robot_xy()
        goal.gate_from.x, goal.gate_from.y = robot_xy if robot_xy else (inside[0], inside[1])
        if self._text('scenario') == 'round_trip':
            # Hat kapi ekseninden gecer: ara noktadan baslar (robot eksene EXIT_MID'de oturtuldu).
            goal.gate_from.x, goal.gate_from.y = self._exit_mid_xy()
        self.get_logger().info(
            f'cikis hatti basi: ({goal.gate_from.x:.2f}, {goal.gate_from.y:.2f})')
        goal.gate_to.x = values[0] - outside_m * math.cos(values[2])
        goal.gate_to.y = values[1] - outside_m * math.sin(values[2])
        goal.gate_speed = float(self._number('room_door_speed_mps'))
        return goal

    def _gate_goal(self) -> Optional[Recover.Goal]:
        """Adimin gecit hedefini kurar: robotun bakis yonunde duz hat, ya da geri cekilme.

        Returns:
            Hedef; poz tanimsizsa None.
        """
        if self.step == PASS_OUT:
            return self._exit_goal()
        if self.step == GO_ELEVATOR:
            return self._elevator_front_goal()
        if self.step == EXIT_MID:
            return self._exit_mid_goal()
        is_elevator = self.step == ENTER_ELEVATOR
        name = 'elevator_front_pose' if is_elevator else 'room_door_pose'
        values = self._pose_values(name)
        start = self._staged_values(name)
        if values is None or start is None:
            return None
        if self.step == RETREAT_ROOM:
            goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_EXIT, gate_reverse=True)
            # Ilerleme gate_from'dan olculur ve ilk 4 s'de en az 2 cm artmali; robot kapida, nokta
            # ise gerisinde kalirsa ilerleme negatif gorunur ve manevra hemen takildi sayilir.
            # gate_from kapinin ilerisine (gecis bitis noktasina) konur, robot hep onun onundedir.
            far = self._number('room_door_pass_m')
            goal.gate_from.x = values[0] + far * math.cos(values[2])
            goal.gate_from.y = values[1] + far * math.sin(values[2])
            goal.gate_to.x, goal.gate_to.y = start[0], start[1]
            goal.gate_speed = float(self._number('retreat_speed_mps'))
            return goal
        length_m = (self._number('elevator_max_travel_m') if is_elevator
                    else self._number('room_door_pass_m'))
        goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_PASS)
        goal.gate_from.x, goal.gate_from.y = start[0], start[1]
        goal.gate_to.x = values[0] + length_m * math.cos(values[2])
        goal.gate_to.y = values[1] + length_m * math.sin(values[2])
        if is_elevator:
            speed_mps = self._number('elevator_speed_mps')
        elif self.room_attempts == 0:
            speed_mps = self._number('room_door_speed_mps')
        else:
            speed_mps = self._number('room_door_retry_speed_mps')
        goal.gate_speed = float(speed_mps)
        return goal

    def _robot_yaw_rad(self) -> Optional[float]:
        """Robotun map cercevesindeki yonunu TF'ten okur.

        Returns:
            Yaw [rad]; TF yoksa None.
        """
        try:
            rotation = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time()).transform.rotation
        except Exception:  # noqa: B902 - TF yoksa pivot beklenir
            return None
        return math.atan2(2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                          1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z))

    def _run_pivot(self) -> None:
        """Oldugu yerde kapiya (disari) bakana kadar yavasca doner, sonra PASS_OUT'a gecer."""
        values = self._pose_values('room_door_pose')
        yaw_rad = self._robot_yaw_rad()
        if values is None or yaw_rad is None:
            self._publish_zero()
            if self._now_s() - self.step_started_s > PROFILE_WAIT_S:
                self._fail('pivot icin robot yonu okunamadi')
            return
        if self._now_s() - self.step_started_s > self._number('pivot_timeout_s'):
            self._publish_zero()
            self._fail('disari bakacak sekilde donme suresi doldu')
            return
        target_rad = values[2] + math.pi
        robot_xy = self._robot_xy()
        mid = self._exit_mid_xy()
        if self._text('scenario') == 'round_trip' and robot_xy and mid:
            target_rad = math.atan2(mid[1] - robot_xy[1], mid[0] - robot_xy[0])
        error_rad = math.atan2(math.sin(target_rad - yaw_rad), math.cos(target_rad - yaw_rad))
        if abs(error_rad) <= self._number('pivot_tolerance_rad'):
            self._publish_zero()
            self.get_logger().info(f'donuldu, kalan aci {error_rad:.3f} rad')
            self._set_step(EXIT_MID if self._text('scenario') == 'round_trip' else PASS_OUT)
            return
        speed = max(self._number('pivot_min_rad_s'),
                    min(self._number('pivot_max_rad_s'), abs(error_rad)))
        command = Twist()
        command.angular.z = math.copysign(speed, error_rad)
        self.cmd_pub.publish(command)

    def _run_gate_step(self) -> None:
        """Monitor profilini ayarlar, GatePass'i gonderir, sonucunu ya da on mesafeyi izler."""
        if self.goal_handle is None:
            self._start_gate_goal()
            return
        if self.step == ENTER_ELEVATOR and self.cancel_sent_s is None:
            self._stop_if_close_enough()
        if self.cancel_sent_s is not None and (
                self._now_s() - self.cancel_sent_s > CANCEL_WAIT_S):
            self._fail('iptal sonucu gelmedi; el ile durdurun')
            return
        if self.result_future is None or not self.result_future.done():
            return
        self._handle_gate_result()

    def _start_gate_goal(self) -> None:
        """Profili RECOVERY'ye alir, kabulden sonra GatePass hedefini gonderir."""
        if self.goal_future is not None:
            self._check_gate_acceptance()
            return
        if not self.gate_profile_on:
            self._set_monitor_profile(SetMonitorProfile.Request.PROFILE_RECOVERY)
            return
        if self.profile_future is not None and not self.profile_future.done():
            if self._now_s() - self.step_started_s > PROFILE_WAIT_S:
                self._fail('monitor RECOVERY profiline gecmedi')
            return
        goal = self._gate_goal()
        if goal is None:
            self._fail('gecit noktasi tanimsiz: [x, y, yaw] gerekir')
            return
        self.goal_future = self.recover_client.send_goal_async(goal)
        self.get_logger().info(
            f'GatePass gonderildi: ({goal.gate_from.x:.2f}, {goal.gate_from.y:.2f}) -> '
            f'({goal.gate_to.x:.2f}, {goal.gate_to.y:.2f}), hiz {goal.gate_speed:.2f}')

    def _check_gate_acceptance(self) -> None:
        """Isler: gonderilen gecit hedefinin kabul sonucu."""
        if not self.goal_future.done():
            return
        handle = self.goal_future.result()
        self.goal_future = None
        if not handle.accepted:
            self._fail('agv_recovery GatePass hedefini reddetti')
            return
        self.goal_handle = handle
        self.result_future = handle.get_result_async()

    def _current_clearance_m(self) -> Optional[float]:
        """Taze taramadan onde kalan mesafeyi hesaplar.

        Returns:
            Mesafe [m]; tarama yok, bayat ya da yetersiz nokta varsa None.
        """
        if self.scan is None or self._now_s() - self.scan_stamp_s > self._number(
                'scan_timeout_s'):
            return None
        scan = self.scan
        return front_clearance_m(
            scan.ranges, scan.angle_min, scan.angle_increment,
            math.radians(self._number('front_half_angle_deg')), scan.range_min, scan.range_max,
            int(self.get_parameter('front_nearest_rank').value),
            self._number('lidar_to_front_edge_m'))

    def _stop_if_close_enough(self) -> None:
        """Onde stop_clearance_m kalinca GatePass'i iptal eder."""
        clearance_m = self._current_clearance_m()
        if clearance_m is None or clearance_m > self._number('stop_clearance_m'):
            return
        self.get_logger().info(f'ASANSORE VARILDI: onde {clearance_m:.2f} m kaldi, duruluyor')
        self.goal_handle.cancel_goal_async()
        self.cancel_sent_s = self._now_s()

    def _finish_exit_mid(self, status: int, message: str) -> None:
        """Ara nokta gecisi bitince robot kapi eksenine oturdu mu diye bakar, sonra cikisa gecer.

        Args:
            status: GatePass sonuc durumu.
            message: GatePass sonuc mesaji.
        """
        if status != GoalStatus.STATUS_SUCCEEDED:
            self._fail(f'cikis ara noktasina gecis basarisiz (durum {status}): {message}')
            return
        robot_xy = self._robot_xy()
        offset_m = self._axis_offset_m(robot_xy) if robot_xy else None
        if offset_m is None or offset_m > self._number('exit_axis_tol_m'):
            self._fail(f'robot kapi eksenine oturmadi (yanal sapma {offset_m}); kapiya girilmedi')
            return
        self.get_logger().info(f'kapi eksenine oturuldu, yanal sapma {offset_m:.2f} m')
        self._set_step(PASS_OUT)

    def _handle_gate_result(self) -> None:
        """Isler: gecit bitince sonraki adima gecer ya da senaryoyu durdurur."""
        status = self.result_future.result().status
        message = self.result_future.result().result.message
        self.goal_handle = None
        if self.step == ENTER_ELEVATOR:
            if self.cancel_sent_s is not None:
                self._set_step(DONE)
            else:
                self._fail(f'kabine giris beklenmedik bitti (durum {status}): {message}')
            return
        if self.step == GO_ELEVATOR:
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info('ASANSOR ONUNE GELINDI: yerinde donup cikilacak')
                self._set_step(PIVOT_OUT)
            else:
                self._fail(f'asansor onune gecis basarisiz (durum {status}): {message}')
            return
        if self.step == EXIT_MID:
            self._finish_exit_mid(status, message)
            return
        if self.step == PASS_OUT:
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info('ON ODADAN CIKILDI: kapinin disinda, navigasyon calisir')
                self._set_monitor_profile(SetMonitorProfile.Request.PROFILE_NAV)
                self._set_step(DONE)
            else:
                self._fail(f'odadan cikis gecisi basarisiz (durum {status}): {message}')
            return
        if self.step == RETREAT_ROOM:
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._set_step(PASS_ROOM_DOOR)
            else:
                self._fail(f'geri cekilme basarisiz (durum {status}): {message}')
            return
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.room_attempts += 1
            if self.room_attempts >= int(self.get_parameter('room_door_max_attempts').value):
                self._fail(f'oda kapisi gecisi {self.room_attempts} denemede basarisiz: {message}')
                return
            self.get_logger().warn(
                f'oda kapisi gecisi takildi ({message}); yavasca geri cekilip yeniden denenecek '
                f'({self.room_attempts}/{self.get_parameter("room_door_max_attempts").value})')
            self._set_step(RETREAT_ROOM)
            return
        if self._text('scenario') == 'round_trip':
            # Profil RECOVERY kalir, navigasyon acilmaz: asansor onune duz gidilir.
            self._set_step(GO_ELEVATOR)
            return
        self._set_monitor_profile(SetMonitorProfile.Request.PROFILE_NAV)
        self._set_step(NAV_ELEVATOR)

    # ---------------------------------------------------------------- bitis

    def _publish_zero(self) -> None:
        """Monitorun recovery girdisine sifir hiz yayinlar."""
        self.cmd_pub.publish(Twist())

    def _finish(self) -> None:
        """Bitis ve hata durumunda sifir komut yayinlar, profili NAV'a alir, dugumu kapatir."""
        self._publish_zero()
        if self.stop_sent == 0 and self.gate_profile_on:
            self._set_monitor_profile(SetMonitorProfile.Request.PROFILE_NAV)
        self.stop_sent += 1
        if self.stop_sent >= STOP_PUBLISH_COUNT:
            self.get_logger().info(f'senaryo sonu: {self.step}')
            rclpy.try_shutdown()

    def shut_down(self) -> None:
        """Kapanirken suren hedefleri iptal eder, sifir komut yayinlar, profili NAV'a alir."""
        if not rclpy.ok():
            return
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        for _ in range(STOP_PUBLISH_COUNT):
            self._publish_zero()
        if self.gate_profile_on:
            self._set_monitor_profile(SetMonitorProfile.Request.PROFILE_NAV)


def main(args: Optional[List[str]] = None) -> None:
    """Dugumu baslatir ve senaryo bitene ya da Ctrl+C gelene kadar calistirir.

    Args:
        args: Komut satiri argumanlari; None ise sys.argv.
    """
    rclpy.init(args=args)
    node = ElevatorScenario()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shut_down()
        node.destroy_node()
        rclpy.try_shutdown()
