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
from typing import List, Optional

from action_msgs.msg import GoalStatus
from agv_manager.core import elevator_route as route_math
from agv_manager.core.cabin_check import Cabin, judge, required_clearance_m
from agv_manager.core.elevator_approach import front_clearance_m
from agv_manager.nodes.bag_recorder import BagRecorder
from agv_nav_msgs.action import ElevatorRide, Recover
from geometry_msgs.msg import Pose, Twist
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

PHASE_DELAY = 'DELAY'
PHASE_START = 'START'
PHASE_CHECK = 'CHECK'
PHASE_CABIN = 'CABIN'
PHASE_PIVOT = 'PIVOT'
PHASE_SEND = 'SEND'
PHASE_ACCEPT = 'ACCEPT'
PHASE_RUN = 'RUN'
PHASE_RETRY = 'RETRY'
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
        self.is_cabin_checked = False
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
        self._declare_parameters()
        self.job: Optional[_Job] = None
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
        self._declare('door_speed_mps', 0.12, 'Oda kapisi gecis hizi [m/s]')
        self._declare('door_retry_speed_mps', 0.12, 'Kapi gecisi yeniden deneme hizi [m/s]')
        self._declare('route_speed_mps', 0.15, 'Oda ici ara rota hizi [m/s]')
        self._declare('cabin_speed_mps', 0.15, 'Kabinden cikis hizi [m/s]')
        self._declare('cabin_enter_speed_mps', 0.30, 'Kabine giris hizi [m/s]')
        self._declare('cabin_slow_clearance_m', 0.80,
                      'Kabine giriste onde bu mesafenin altinda yavaslanir [m]; 0 kapatir')
        self._declare('cabin_slow_speed_mps', 0.15, 'Kabine giriste duvara yakin hiz [m/s]')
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
        self._declare('cabin_check_enabled', True, 'Biniste once kabinin bos oldugunu denetle')
        self._declare('cabin_check_window_s', 15.0,
                      'Kabin dolu gorunurse bosalmasi icin beklenen en uzun sure [s]')
        self._declare('cabin_check_tolerance_m', 0.20, 'Kabin bosluk denetimi hata payi [m]')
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
        self._declare('relay_max_linear_mps', 0.30, 'Aktarilan komutun dogrusal hiz tavani [m/s]')
        self._declare('relay_max_angular_rad_s', 0.30, 'Aktarilan komut donme hizi tavani [rad/s]')

    # ---------------------------------------------------------------- girdiler

    def _now_s(self) -> float:
        """Saat degerini saniye olarak verir.

        Returns:
            Dugum saati [s].
        """
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_scan(self, message: LaserScan) -> None:
        """Son taramayi ve geldigi zamani saklar.

        Args:
            message: Lidar taramasi.
        """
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
            delay_s = self._number('start_delay_s')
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
                    PHASE_CABIN: self._step_cabin, PHASE_ACCEPT: self._step_accept,
                    PHASE_RUN: self._step_run,
                    PHASE_RETRY: self._step_retry}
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
                            > self._number('exit_heading_min_distance_m'))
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
        if (job.stage == route_math.STAGE_ENTER_CABIN and job.index == 0
                and not job.is_cabin_checked and self.get_parameter('cabin_check_enabled').value):
            self._set_phase(job, PHASE_CABIN, 'CABIN_CHECK')
            return
        error_rad = route_math.wrap_angle_rad(self._target_heading_rad(job, pose) - pose[2])
        if abs(error_rad) <= self._number('pivot_tolerance_rad'):
            self._set_phase(job, PHASE_SEND, 'GATE_PASS')
            job.kind = KIND_GATE
            return
        needs_check = job.stage == route_math.STAGE_EXIT_CABIN
        self._set_phase(job, PHASE_CHECK if needs_check else PHASE_PIVOT,
                        'CABIN_TURN_CHECK' if needs_check else 'PIVOT')

    def _step_cabin(self, job: _Job, pose: route_math.Pose) -> None:
        """Kabine girmeden once onde beklenen derinlik kadar bosluk var mi denetler.

        Dolu gorunurse pencere suresince bosalmasi beklenir; bosalmazsa asama cabin_occupied
        ile biter. Olculemezse (tarama yok) girise izin verilir; yavaslama korumasi surer.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        self.cmd_pub.publish(Twist())
        cabin = job.route[-1]
        required_m = required_clearance_m(
            (pose[0], pose[1]), (cabin[0], cabin[1]), self._number('stop_clearance_m'),
            self._number('cabin_check_tolerance_m'))
        clearance_m = self._front_clearance_m()
        verdict = judge(clearance_m, required_m)
        waited_s = self._now_s() - job.phase_started_s
        if verdict is Cabin.EMPTY or (verdict is Cabin.UNKNOWN and waited_s > SCAN_WAIT_S):
            job.is_cabin_checked = True
            self._set_phase(job, PHASE_START)
            return
        if verdict is Cabin.OCCUPIED and waited_s > self._number('cabin_check_window_s'):
            self._finish(job, False, ElevatorRide.Result.REASON_CABIN_OCCUPIED,
                         f'kabin dolu: onde {clearance_m:.2f} m bosluk, '
                         f'gereken {required_m:.2f} m')

    def _step_check(self, job: _Job, pose: route_math.Pose) -> None:
        """Kabinde donmeden once cevre boslugunu denetler.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        scan = self._fresh_scan()
        nearest = None if scan is None else route_math.pivot_nearest_point(
            scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
            self._number('lidar_x_m'), self._number('pivot_self_half_m'),
            int(self.get_parameter('pivot_nearest_rank').value),
            math.radians(self._number('pivot_max_bearing_deg')))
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
            job.kind = KIND_GATE
            self._set_phase(job, PHASE_SEND, 'GATE_PASS')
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
        if job.kind == KIND_RETREAT:
            # Ilerleme gate_from'dan olculur; robot kapidayken nokta gerisinde kalirsa ilerleme
            # negatif gorunur. gate_from kapinin ilerisine (door_in) konur, robot onun onundedir.
            goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_EXIT, gate_reverse=True)
            goal.gate_from.x, goal.gate_from.y = job.route[1][0], job.route[1][1]
            goal.gate_to.x, goal.gate_to.y = job.route[0][0], job.route[0][1]
            goal.gate_speed = float(self._number('retreat_speed_mps'))
            return goal
        goal = Recover.Goal(reason=Recover.Goal.REASON_GATE_PASS)
        goal.gate_from.x, goal.gate_from.y = pose[0], pose[1]
        goal.gate_to.x, goal.gate_to.y = target
        goal.gate_speed = float(route_math.segment_speed_mps(
            job.stage, job.index, count, job.attempts, self.speeds))
        goal.gate_path_fallback_m = float(self._path_fallback_m(job, count))
        return goal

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
        """Calisan GatePass'i izler: kabinde on mesafede durdurur, bitince sonucu isler.

        Args:
            job: Suren asama.
            pose: Robot konumu.
        """
        if (job.stage == route_math.STAGE_ENTER_CABIN and job.kind == KIND_GATE
                and job.cancel_sent_s is None):
            self._stop_if_close_enough(job)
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
        stopped_by_clearance = job.cancel_sent_s is not None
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

    def _stop_if_close_enough(self, job: _Job) -> None:
        """Kabinde onde stop_clearance_m kalinca GatePass'i iptal eder.

        Args:
            job: Suren asama.
        """
        clearance_m = self._front_clearance_m()
        if clearance_m is None or clearance_m > self._number('stop_clearance_m'):
            return
        self.get_logger().info(f'ASANSORE VARILDI: onde {clearance_m:.2f} m kaldi, duruluyor')
        job.recover_handle.cancel_goal_async()
        job.cancel_sent_s = self._now_s()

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
        if job.stage == route_math.STAGE_ENTER_CABIN:
            self._finish(job, True, ElevatorRide.Result.REASON_OK, 'kabine girildi')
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
        self._set_phase(job, PHASE_START)

    def shut_down(self) -> None:
        """Kapanirken suren hedefi iptal eder ve sifir komut yayinlar."""
        self.recorder.close()
        if not rclpy.ok():
            return
        job = self.job
        if job is not None and job.recover_handle is not None:
            job.recover_handle.cancel_goal_async()
        for _ in range(STOP_PUBLISH_COUNT):
            self.cmd_pub.publish(Twist())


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
