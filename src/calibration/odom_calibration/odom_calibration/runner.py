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

"""Kosucunun ROS tarafi: RunSpec'i odometri geri beslemesi ve guvenlik durdurmalariyla yurutur."""

from dataclasses import dataclass, field
import math
import time
from typing import Callable, Dict, Optional, Tuple

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from .calib_math import quaternion_to_yaw, unwrap_step
from .motion import check_command, Limits, Pose, SegmentController
from .safety import SafetyConfig, SafetyMonitor, Snapshot

DRIVER_NODE = 'roboteq_driver'
"""Varsayilan surucu dugum adi."""
PARAM_NAMES = ['wheel_radius', 'track_width', 'gear_ratio', 'max_motor_rpm', 'max_linear_vel',
               'max_angular_vel', 'linear_decel', 'angular_decel']
TICK_HZ = 20.0
"""Kontrol ve cmd_vel yayin hizi [Hz]."""
FINAL_WAIT_S = 2.0
"""Son parcadan sonra sifir komutla beklenen sure [s]."""


class PreflightError(RuntimeError):
    """Kosu oncesi kontrol basarisiz oldu (surucu yok, hata var, baska yayinci var vb.)."""


class CommandRefused(RuntimeError):
    """Kosu surucu sinirlarina ya da operator limitlerine uymadigi icin reddedildi."""


@dataclass
class ExecConfig:
    """Bir kosunun yurutme ayarlari.

    Attributes:
        safety: Durdurma esikleri.
        latency: Frenleme payina eklenen komut gecikmesi [s].
        allow_fast: True ise FAST_LINEAR ustu hiza izin verilir.
        final_wait: Son parcadan sonra sifir komutla beklenen sure [s].
        preflight_timeout: Kosu oncesi kontrolde veri bekleme suresi [s].
    """

    safety: SafetyConfig = field(default_factory=SafetyConfig)
    latency: float = 0.1
    allow_fast: bool = False
    final_wait: float = FINAL_WAIT_S
    preflight_timeout: float = 6.0


@dataclass
class RunOutcome:
    """Bir kosunun sonucu.

    Attributes:
        rows: Kayit satirlari (CSV'ye yazilacak).
        marks: Parca isaretleri.
        completed: Kosu durdurulmadan bitti mi.
        abort_reason: Durdurma nedeni ya da None.
        started: Kosu basinin duvar saati zamani (time.time()).
    """

    rows: list
    marks: list
    completed: bool
    abort_reason: Optional[str]
    started: float


def _kv(status: object) -> Dict[str, str]:
    """Diagnostics durumunun anahtar/deger ciftlerini sozluge cevirir."""
    return {kv.key: kv.value for kv in status.values}


def _num(d: Dict[str, str], key: str) -> float:
    """Sozlukteki degeri float yapar; yoksa ya da bozuksa NaN dondurur."""
    try:
        return float(d.get(key, 'nan'))
    except ValueError:
        return float('nan')


class RunnerNode(Node):
    """Surucuye cmd_vel yayinlayip odom, joint_states ve diagnostics'i kaydeden dugum."""

    def __init__(self, driver_node: str = DRIVER_NODE) -> None:
        """Yayinci, abonelik ve servis istemcilerini kurar.

        Args:
            driver_node: Surucu dugum adi (servis yollari bundan turetilir).
        """
        super().__init__('odom_calibration')
        self._driver = driver_node
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'wheel_odom', self._on_odom, 50)
        self.create_subscription(JointState, 'joint_states', self._on_joint, 50)
        self.create_subscription(DiagnosticArray, 'diagnostics', self._on_diag, 10)
        self.cli_reset = self.create_client(Trigger, f'/{driver_node}/reset_odometry')
        self.cli_estop = self.create_client(Trigger, f'/{driver_node}/emergency_stop')
        self.cli_clear = self.create_client(Trigger, f'/{driver_node}/clear_faults')
        self.cli_params = self.create_client(GetParameters, f'/{driver_node}/get_parameters')
        self.odom: Optional[Tuple[float, ...]] = None    # (x, y, yaw, v, w, stamp)
        self.odom_rx: Optional[float] = None
        self.joint: Optional[Tuple[float, ...]] = None   # (sol_konum, sag_konum, sol_hiz, sag_hiz)
        self.diag: Optional[Dict[str, str]] = None
        self.diag_level = 0
        self.diag_message = ''
        self.diag_rx = None
        self.rec_rows = None
        self.origin = None
        self.yaw_unw = 0.0
        self.joint0 = None
        self.t0 = 0.0
        self.cur = {'seg': -1, 'phase': 'idle', 'cmd_v': 0.0, 'cmd_w': 0.0, 'published': 0}

    def _on_odom(self, msg: Odometry) -> None:
        """Odometriyi saklar; kayit aciksa bir satir ekler."""
        q = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(q.z, q.w)
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.odom = (x, y, yaw, v, w, stamp)
        self.odom_rx = time.monotonic()
        if self.origin is not None:
            self.yaw_unw = unwrap_step(self.yaw_unw, yaw)
            if self.rec_rows is not None:
                self.rec_rows.append(self._row())

    def _on_joint(self, msg: JointState) -> None:
        """Tekerlek eklem durumunu saklar; kayit baslamissa ilk degeri sifir noktasi yapar."""
        names = list(msg.name)
        try:
            li, ri = names.index('left_wheel_joint'), names.index('right_wheel_joint')
        except ValueError:
            # Adlar yoksa surucunun varsayilan sirasi (sol, sag) varsayilir.
            li, ri = 0, 1
        if len(msg.position) > max(li, ri):
            vel = list(msg.velocity) + [float('nan')] * 2
            self.joint = (msg.position[li], msg.position[ri], vel[li], vel[ri])
            if self.origin is not None and self.joint0 is None:
                self.joint0 = (msg.position[li], msg.position[ri])

    def _on_diag(self, msg: DiagnosticArray) -> None:
        """Surucuye ait diagnostics durumunu saklar."""
        for st in msg.status:
            if st.name.startswith('roboteq_driver'):
                self.diag = _kv(st)
                level = st.level
                self.diag_level = (int.from_bytes(level, 'little') if isinstance(level, bytes)
                                   else int(level))
                self.diag_message = st.message
                self.diag_rx = time.monotonic()

    def rel_pose(self) -> Pose:
        """Kosunun baslangic cercevesinde guncel pozu verir (yaw acilmis)."""
        x0, y0, yaw0 = self.origin
        x, y = self.odom[0], self.odom[1]
        dx, dy = x - x0, y - y0
        c, s = math.cos(yaw0), math.sin(yaw0)
        return Pose(c * dx + s * dy, -s * dx + c * dy, self.yaw_unw - yaw0)

    def _row(self) -> dict:
        """Guncel verilerden bir CSV satiri kurar."""
        p = self.rel_pose()
        d = self.diag or {}
        j = self.joint
        j0 = self.joint0
        jl = jr = None
        if j is not None and j0 is not None:
            jl, jr = j[0] - j0[0], j[1] - j0[1]
        return {
            't': time.monotonic() - self.t0, 'stamp': self.odom[5],
            'seg': self.cur['seg'], 'phase': self.cur['phase'],
            'x': p.x, 'y': p.y, 'yaw': p.yaw, 'odom_v': self.odom[3], 'odom_w': self.odom[4],
            'cmd_v': self.cur['cmd_v'], 'cmd_w': self.cur['cmd_w'],
            'cmd_published': self.cur['published'],
            'joint_left': jl, 'joint_right': jr,
            'joint_left_vel': None if j is None else j[2],
            'joint_right_vel': None if j is None else j[3],
            'rpm_ch1': _num(d, 'motor_rpm_ch1'), 'rpm_ch2': _num(d, 'motor_rpm_ch2'),
            'amps_ch1': _num(d, 'motor_amps_ch1'), 'amps_ch2': _num(d, 'motor_amps_ch2'),
            'fault_flags': d.get('fault_flags', ''),
            'motor_flags_ch1': d.get('motor_flags_ch1', ''),
            'motor_flags_ch2': d.get('motor_flags_ch2', ''),
            'battery_v': _num(d, 'battery_v'), 'temp_mcu_c': _num(d, 'temp_mcu_c'),
            'temp_heatsink_1_c': _num(d, 'temp_heatsink_1_c'), 'link': d.get('link', ''),
            'diag_level': self.diag_level, 'count_rate_hz': _num(d, 'count_sample_rate_hz'),
            'bad_lines': _num(d, 'bad_lines'), 'nacks': _num(d, 'nacks'),
            'odom_glitches': _num(d, 'odom_glitches'),
        }

    def spin_for(self, seconds: float) -> None:
        """Verilen sure boyunca mesajlari isler."""
        self.spin_until(time.monotonic() + seconds)

    def spin_until(self, deadline: float) -> None:
        """Monotonic saat verilen ana gelene kadar mesajlari isler."""
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0:
                return
            rclpy.spin_once(self, timeout_sec=min(rem, 0.01))

    def call(self, client: object, request: object, timeout: float = 3.0) -> Optional[object]:
        """Servis cagrisini konulari islemeyi surdurerek bekler.

        Args:
            client: Servis istemcisi.
            request: Istek mesaji.
            timeout: En uzun bekleme [s].

        Returns:
            Cevap; zaman asiminda None.
        """
        fut = client.call_async(request)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
        return fut.result() if fut.done() else None

    def publish(self, v: float, w: float) -> None:
        """Bir cmd_vel mesaji yayinlar."""
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.pub.publish(msg)

    def publish_zero(self, n: int = 5) -> None:
        """Art arda n sifir komut yayinlar; her cikista cagrilir."""
        try:
            for _ in range(n):
                self.pub.publish(Twist())
                time.sleep(0.02)
        except Exception:
            # Baglam kapanmis olabilir; yapilacak baska bir sey yok.
            pass

    def read_driver_params(self, timeout: float = 3.0) -> Optional[Dict[str, float]]:
        """Surucu parametrelerini okur (adlar API.md'deki gibi).

        Args:
            timeout: Servis ve cevap icin bekleme [s].

        Returns:
            Parametre sozlugu; okunamazsa None.
        """
        if not self.cli_params.wait_for_service(timeout_sec=timeout):
            return None
        req = GetParameters.Request()
        req.names = PARAM_NAMES
        res = self.call(self.cli_params, req, timeout)
        if res is None:
            return None
        out = {}
        for name, val in zip(PARAM_NAMES, res.values):
            if val.type == ParameterType.PARAMETER_DOUBLE:
                out[name] = val.double_value
            elif val.type == ParameterType.PARAMETER_INTEGER:
                out[name] = float(val.integer_value)
        return out

    def preflight(self, timeout: float) -> None:
        """Surucu calismiyorsa ya da baska biri komut veriyorsa hata firlatir.

        Args:
            timeout: Odom, joint_states ve diagnostics bekleme suresi [s].

        Raises:
            PreflightError: Veri yok, baglanti Running degil, hata var, ikinci cmd_vel
                yayincisi var ya da servisler hazir degil.
        """
        end = time.monotonic() + timeout
        while time.monotonic() < end and (
                self.odom is None or self.diag is None or self.joint is None):
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.odom is None:
            raise PreflightError('no /wheel_odom received: is the driver running '
                                 '(ros2 launch bringup roboteq.launch.py)?')
        if self.diag is None:
            raise PreflightError('no /diagnostics received from the driver')
        if self.joint is None:
            # Yaricap ve iz genisligi onerileri teker acisindan hesaplanir; veri yoksa
            # kosu bos sonuc uretir.
            raise PreflightError('no /joint_states received: the driver must publish '
                                 'wheel angles for the calibration math')
        link = self.diag.get('link', '')
        if link != 'Running':
            raise PreflightError(f"controller link is '{link}', not Running")
        if self.diag_level >= 2 or self.diag.get('fault_flags', 'none') not in ('none', ''):
            raise PreflightError(f'driver reports a fault: {self.diag_message} '
                                 f'({self.diag.get("fault_flags")}); clear it first')
        # Yayinci sayilmadan once kesif tamamlanmali, yoksa ikinci yayinci kacar.
        self.spin_for(0.5)
        if self.count_publishers('cmd_vel') > 1:
            raise PreflightError('another node publishes /cmd_vel (udp_teleop / manual_drive / '
                                 'ros2 topic pub?): stop it, it would fight the test')
        if self.count_subscribers('cmd_vel') < 1:
            raise PreflightError('nobody subscribes to /cmd_vel (driver not running?)')
        for cli in (self.cli_reset, self.cli_estop, self.cli_clear):
            if not cli.wait_for_service(timeout_sec=2.0):
                raise PreflightError(f'service {cli.srv_name} not available')

    def reset_and_set_origin(self) -> None:
        """Odometriyi sifirlar ve sonraki odom mesajini kosunun baslangic noktasi yapar."""
        res = self.call(self.cli_reset, Trigger.Request())
        if res is None or not res.success:
            raise PreflightError('reset_odometry failed')
        # Sifirlamadan once yoldaki mesajlar atilir; sonraki mesaj baslangic olur.
        self.spin_for(0.3)
        seq_end = time.monotonic() + 2.0
        self.odom_rx = None
        while self.odom_rx is None and time.monotonic() < seq_end:
            rclpy.spin_once(self, timeout_sec=0.02)
        if self.odom_rx is None:
            raise PreflightError('no /wheel_odom after reset_odometry')
        x, y, yaw = self.odom[0], self.odom[1], self.odom[2]
        self.joint0 = None
        self.yaw_unw = yaw
        self.origin = (x, y, yaw)
        self.spin_for(0.1)

    def snapshot(self, t: float) -> Snapshot:
        """Guvenlik izleyicisi icin guncel degerlerin bir ornegini alir."""
        now = time.monotonic()
        d = self.diag or {}
        p = self.rel_pose() if self.origin is not None and self.odom is not None else Pose(0, 0, 0)
        return Snapshot(
            elapsed=t, have_odom=self.odom_rx is not None,
            odom_age=float('inf') if self.odom_rx is None else now - self.odom_rx,
            have_diag=self.diag_rx is not None,
            diag_age=float('inf') if self.diag_rx is None else now - self.diag_rx,
            diag_level=self.diag_level, diag_message=self.diag_message,
            link=d.get('link', ''), fault_flags=d.get('fault_flags', 'none'),
            motor_flags=(d.get('motor_flags_ch1', 'none'), d.get('motor_flags_ch2', 'none')),
            dist_from_start=math.hypot(p.x, p.y), cmd_v=self.cur['cmd_v'], cmd_w=self.cur['cmd_w'],
            odom_v=self.odom[3] if self.odom else float('nan'),
            odom_w=self.odom[4] if self.odom else float('nan'))

    def execute(self, spec: object, cfg: ExecConfig, limits: Limits,
                log: Callable[[str], None] = print) -> RunOutcome:
        """Kosuyu yurutur; ne olursa olsun sifir komutla biter.

        Args:
            spec: Yurutulecek RunSpec.
            cfg: Yurutme ayarlari.
            limits: Surucu sinirlari.
            log: Ilerleme satirlarini yazan fonksiyon.

        Returns:
            Kosu sonucu.

        Raises:
            CommandRefused: Kosu sinirlara uymuyorsa, hareket baslamadan once.
            PreflightError: Kosu oncesi kontrol basarisizsa, hareket baslamadan once.
        """
        for seg in spec.segments:
            err = check_command(seg.v, seg.w, limits, cfg.allow_fast)
            if err:
                raise CommandRefused(err)
        if spec.extent > cfg.safety.max_distance:
            raise CommandRefused(
                f'this run reaches about {spec.extent:.2f} m from the start, above the '
                f'--max-distance limit {cfg.safety.max_distance:.2f} m')
        self.preflight(cfg.preflight_timeout)
        self.reset_and_set_origin()

        monitor = SafetyMonitor(cfg.safety)
        rows, marks = [], []
        self.rec_rows = rows
        self.t0 = time.monotonic()
        started = time.time()
        abort = None
        period = 1.0 / TICK_HZ
        try:
            for idx, seg in enumerate(spec.segments):
                ctl = SegmentController(seg, limits.linear_decel, limits.angular_decel,
                                        cfg.latency)
                self.cur.update(seg=idx, phase='move', cmd_v=0.0, cmd_w=0.0, published=0)
                if seg.action:
                    cli = self.cli_estop if seg.action == 'estop' else self.cli_clear
                    res = self.call(cli, Trigger.Request())
                    log(f'    {seg.action}: {"ok" if res and res.success else "FAILED"}')
                mark = {'name': seg.name, 'index': idx, 't_start': time.monotonic() - self.t0,
                        'silent': seg.silent, 'action': seg.action, 'stop_on': seg.stop_on,
                        'v': seg.v, 'w': seg.w, 'duration': seg.duration}
                marks.append(mark)
                log(f'  [{idx + 1}/{len(spec.segments)}] {seg.name}')
                next_tick = time.monotonic()
                while abort is None:
                    next_tick += period
                    self.spin_until(next_tick)
                    t = time.monotonic() - self.t0
                    abort = monitor.check(self.snapshot(t), tolerant=seg.tolerant)
                    if abort:
                        break
                    cmd = ctl.update(self.rel_pose(), self.odom[3], self.odom[4], t)
                    self.cur.update(phase=ctl.phase, cmd_v=cmd.v, cmd_w=cmd.w,
                                    published=1 if cmd.publish else 0)
                    if cmd.publish:
                        self.publish(cmd.v, cmd.w)
                    if cmd.done:
                        break
                    if t - mark['t_start'] > seg.time_limit():
                        abort = f"segment '{seg.name}' did not finish in {seg.time_limit():.0f} s"
                mark['t_end'] = time.monotonic() - self.t0
                if abort:
                    break
            if abort is None and not (spec.segments and spec.segments[-1].tolerant):
                abort = self._final_wait(monitor, cfg.final_wait, period, len(spec.segments))
        except KeyboardInterrupt:
            abort = 'Ctrl+C'
        finally:
            self.cur.update(phase='zero', cmd_v=0.0, cmd_w=0.0, published=1)
            self.publish_zero()
            if marks and 't_end' not in marks[-1]:
                marks[-1]['t_end'] = time.monotonic() - self.t0
            self.rec_rows = None
        return RunOutcome(rows, marks, abort is None, abort, started)

    def _final_wait(self, monitor: SafetyMonitor, seconds: float, period: float,
                    seg_index: int) -> Optional[str]:
        """Arac dinlenirken sifir komut verir; guvenlik izleyicisi acik kalir.

        Returns:
            Durdurma nedeni ya da None.
        """
        self.cur.update(seg=seg_index, phase='wait', cmd_v=0.0, cmd_w=0.0, published=1)
        end = time.monotonic() + seconds
        next_tick = time.monotonic()
        while time.monotonic() < end:
            next_tick += period
            self.spin_until(next_tick)
            reason = monitor.check(self.snapshot(time.monotonic() - self.t0))
            if reason:
                return reason
            self.publish(0.0, 0.0)
        return None
