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

"""roboteq_node yerine gecen yazilim taklidi (prova ve testler; motor ve seri port yok).

Surucunun ROS arayuzunu taklit eder (girdi cmd_vel; cikti odom, joint_states, diagnostics;
reset_odometry / emergency_stop / clear_faults servisleri; parametreler) ve ayni komut
kurallarini uygular: zaman asimindan eski cmd_vel sifir demektir, hizlar kirpilir ve
rampalanir, hata bayragi sifira zorlar. Benzetilen aracin *gercek* tekerlek yaricaplari ve
iz genisligi (true_radius_left, true_radius_right, true_track parametreleri) surucunun
nominal degerlerinden farkli olabilir; boylece kalibrasyon matematigi bilinen bir gercege
karsi denenir.
"""

import math
import time
from typing import Optional, Tuple

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


def ramp_toward(cur: float, target: float, dt: float, accel: float, decel: float) -> float:
    """Surucunun rampToward kuraliyla hizi hedefe yaklastirir: yon degisimi once sifirdan gecer.

    Args:
        cur: Guncel hiz.
        target: Hedef hiz.
        dt: Adim suresi [s].
        accel: Buyuklugu artarken izin verilen ivme [birim/s^2].
        decel: Buyuklugu azalirken izin verilen ivme [birim/s^2].

    Returns:
        Yeni hiz.
    """
    if cur != 0.0 and target * cur < 0.0:
        target = 0.0
    step = (accel if abs(target) > abs(cur) else decel) * dt
    if target > cur:
        return min(target, cur + step)
    return max(target, cur - step)


class FakeRobot(Node):
    """Surucu arayuzunu taklit eden dugum; dugum adi gercek surucuyle ayni (roboteq_driver)."""

    def __init__(self) -> None:
        """Parametreleri, benzetim durumunu, yayincilari ve servisleri kurar."""
        super().__init__('roboteq_driver')

        def d(name: str, default: float, description: str):
            return self.declare_parameter(
                name, default, ParameterDescriptor(description=description))

        self.r = d('wheel_radius', 0.10, 'Nominal tekerlek yaricapi [m]').value
        self.b = d('track_width', 0.535, 'Nominal iz genisligi [m]').value
        self.gear = d('gear_ratio', 15.0, 'Motor devri / tekerlek devri').value
        self.max_rpm = d('max_motor_rpm', 600.0, 'Motor mili devir siniri [rpm]').value
        self.max_lin = d('max_linear_vel', 0.5, 'Dogrusal hiz siniri [m/s]').value
        self.max_ang = d('max_angular_vel', 1.0, 'Acisal hiz siniri [rad/s]').value
        self.lin_acc = d('linear_accel', 0.5, 'Dogrusal hizlanma [m/s^2]').value
        self.lin_dec = d('linear_decel', 1.0, 'Dogrusal yavaslama [m/s^2]').value
        self.ang_acc = d('angular_accel', 1.0, 'Acisal hizlanma [rad/s^2]').value
        self.ang_dec = d('angular_decel', 2.0, 'Acisal yavaslama [rad/s^2]').value
        self.timeout = d('cmd_vel_timeout', 0.25, 'cmd_vel zaman asimi [s]').value
        self.true_rl = d('true_radius_left', self.r, 'Gercek sol yaricap [m]').value
        self.true_rr = d('true_radius_right', self.r, 'Gercek sag yaricap [m]').value
        self.true_b = d('true_track', self.b, 'Gercek iz genisligi [m]').value
        self.max_wheel = self.max_rpm / self.gear * 2.0 * math.pi / 60.0 * self.r

        # Testlerin kurcalayabildigi durum: hata bayraklari, donmus arac ve kesilen yayinlar.
        self.fault_flags = 'none'
        self.motor_flags = 'none'
        self.frozen = False
        self.drop_odom = False
        self.drop_diag = False
        self.cmd: Tuple[float, float] = (0.0, 0.0)
        self.cmd_time: Optional[float] = None
        self.cur_v = self.cur_w = 0.0
        # Tekerlek acilari [rad]: enkoderlerin gordugu.
        self.th_l = self.th_r = 0.0
        self.od_x = self.od_y = self.od_yaw = 0.0
        self.true_x = self.true_y = self.true_yaw = 0.0
        # Her tekerlegin zeminde gercekte yuvarlandigi mesafe [m].
        self.true_dl = self.true_dr = 0.0
        self.last = time.monotonic()
        self.od_v = self.od_w = 0.0

        self.odom_pub = self.create_publisher(Odometry, 'wheel_odom', 20)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 20)
        self.diag_pub = self.create_publisher(DiagnosticArray, 'diagnostics', 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_service(Trigger, '~/reset_odometry', self._reset)
        self.create_service(Trigger, '~/emergency_stop', self._estop)
        self.create_service(Trigger, '~/clear_faults', self._clear)
        self.create_timer(0.01, self._step)
        self.create_timer(0.02, self._publish)
        self.create_timer(0.5, self._diagnostics)

    def _on_cmd(self, msg: Twist) -> None:
        """Komutu ve alinma zamanini saklar."""
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_time = time.monotonic()

    def _reset(self, _req: object, res: object) -> object:
        """reset_odometry servisi: odometriyi ve tekerlek acilarini sifirlar."""
        self.od_x = self.od_y = self.od_yaw = 0.0
        self.th_l = self.th_r = 0.0
        res.success, res.message = True, 'odometry reset'
        return res

    def _estop(self, _req: object, res: object) -> object:
        """emergency_stop servisi: EStop hatasi koyar ve hizi sifirlar."""
        self.fault_flags = 'EStop'
        self.cur_v = self.cur_w = 0.0
        res.success, res.message = True, 'emergency stop sent'
        return res

    def _clear(self, _req: object, res: object) -> object:
        """clear_faults servisi: hata bayragini kaldirir."""
        self.fault_flags = 'none'
        self.cur_v = self.cur_w = 0.0
        res.success, res.message = True, 'emergency stop release sent'
        return res

    def _step(self) -> None:
        """Benzetimi bir adim ilerletir: komut kurallari, gercek hareket ve odometri."""
        now = time.monotonic()
        dt = min(0.1, now - self.last)
        self.last = now
        fresh = self.cmd_time is not None and now - self.cmd_time <= self.timeout
        if self.fault_flags != 'none' or not fresh or self.frozen:
            self.cur_v = self.cur_w = 0.0
        else:
            tv = max(-self.max_lin, min(self.max_lin, self.cmd[0]))
            tw = max(-self.max_ang, min(self.max_ang, self.cmd[1]))
            self.cur_v = ramp_toward(self.cur_v, tv, dt, self.lin_acc, self.lin_dec)
            self.cur_w = ramp_toward(self.cur_w, tw, dt, self.ang_acc, self.ang_dec)
            wheel = abs(self.cur_v) + abs(self.cur_w) * self.b / 2.0
            if wheel > self.max_wheel:
                k = self.max_wheel / wheel
                self.cur_v *= k
                self.cur_w *= k
        # Kapali cevrim tekerlek hizlari surucunun nominal geometrisinden hesaplanir.
        wl = (self.cur_v - self.cur_w * self.b / 2.0) / self.r
        wr = (self.cur_v + self.cur_w * self.b / 2.0) / self.r
        self.th_l += wl * dt
        self.th_r += wr * dt
        # Gercek hareket: tekerlekler gercek yaricapla zeminde yuvarlanir.
        dl, dr = self.true_rl * wl * dt, self.true_rr * wr * dt
        self.true_dl += dl
        self.true_dr += dr
        ds, dyaw = (dl + dr) / 2.0, (dr - dl) / self.true_b
        self.true_x += ds * math.cos(self.true_yaw + dyaw / 2.0)
        self.true_y += ds * math.sin(self.true_yaw + dyaw / 2.0)
        self.true_yaw += dyaw
        # Odometri surucunun hesabiyla (nominal r ve b) ilerler.
        ods = self.r * (wl + wr) / 2.0 * dt
        odyaw = self.r * (wr - wl) / self.b * dt
        self.od_x += ods * math.cos(self.od_yaw + odyaw / 2.0)
        self.od_y += ods * math.sin(self.od_yaw + odyaw / 2.0)
        self.od_yaw += odyaw
        self.od_v, self.od_w = self.r * (wl + wr) / 2.0, self.r * (wr - wl) / self.b
        self.wl, self.wr = wl, wr

    def _publish(self) -> None:
        """Odom ve joint_states mesajlarini yayinlar (drop_odom ise yayinlamaz)."""
        if self.drop_odom:
            return
        stamp = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id, o.child_frame_id = 'odom', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = self.od_x, self.od_y
        o.pose.pose.orientation.z = math.sin(self.od_yaw / 2.0)
        o.pose.pose.orientation.w = math.cos(self.od_yaw / 2.0)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.od_v, self.od_w
        self.odom_pub.publish(o)
        j = JointState()
        j.header.stamp = stamp
        j.name = ['left_wheel_joint', 'right_wheel_joint']
        j.position = [self.th_l, self.th_r]
        j.velocity = [getattr(self, 'wl', 0.0), getattr(self, 'wr', 0.0)]
        self.joint_pub.publish(j)

    def _diagnostics(self) -> None:
        """Surucununkine benzer diagnostics durumunu yayinlar (drop_diag ise yayinlamaz)."""
        if self.drop_diag:
            return
        st = DiagnosticStatus()
        st.name, st.hardware_id = 'roboteq_driver: motor controller', 'fake_roboteq'
        faulted = self.fault_flags != 'none'
        st.level = DiagnosticStatus.ERROR if faulted else (
            DiagnosticStatus.WARN if self.motor_flags != 'none' else DiagnosticStatus.OK)
        st.message = 'controller fault' if faulted else 'OK'
        rpm_r = getattr(self, 'wr', 0.0) * self.gear * 60.0 / (2.0 * math.pi)
        rpm_l = getattr(self, 'wl', 0.0) * self.gear * 60.0 / (2.0 * math.pi)
        kv = {
            'link': 'Running', 'telemetry_mode': 'stream', 'count_sample_rate_hz': '100.0',
            'fault_flags': self.fault_flags, 'motor_flags_ch1': self.motor_flags,
            'motor_flags_ch2': self.motor_flags, 'battery_v': '27.8', 'temp_mcu_c': '35',
            'temp_heatsink_1_c': '34', 'motor_amps_ch1': f'{1.0 + abs(rpm_r) / 300:.1f}',
            'motor_amps_ch2': f'{1.0 + abs(rpm_l) / 300:.1f}', 'motor_rpm_ch1': f'{rpm_r:.0f}',
            'motor_rpm_ch2': f'{rpm_l:.0f}', 'bad_lines': '0', 'nacks': '0',
            'odom_glitches': '0',
        }
        st.values = [KeyValue(key=k, value=v) for k, v in kv.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status.append(st)
        self.diag_pub.publish(arr)


def main(args: Optional[list] = None) -> None:
    """Sahte robotu baslatir; Ctrl+C ile durur."""
    rclpy.init(args=args)
    node = FakeRobot()
    node.get_logger().info('fake robot up (no motor, no serial port). Ctrl+C to stop.')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
