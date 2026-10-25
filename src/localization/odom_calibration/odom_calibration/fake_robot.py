"""A software stand-in for roboteq_node (rehearsal and tests; no motor, no serial port).

It mimics the driver's ROS interface (cmd_vel in; odom, joint_states, diagnostics out; the
reset_odometry / emergency_stop / clear_faults services; the parameters) with the same
command rules: cmd_vel older than the timeout means zero, speeds are clipped and ramped,
a fault flag forces zero. The simulated vehicle has *true* wheel radii and track width that
may differ from the driver's nominal ones (parameters true_radius_left, true_radius_right,
true_track), so the calibration math can be rehearsed against a known truth.
"""

import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


def ramp_toward(cur, target, dt, accel, decel):
    """Same rule as the driver's rampToward: a direction change goes through zero first."""
    if cur != 0.0 and target * cur < 0.0:
        target = 0.0
    step = (accel if abs(target) > abs(cur) else decel) * dt
    if target > cur:
        return min(target, cur + step)
    return max(target, cur - step)


class FakeRobot(Node):
    def __init__(self):
        super().__init__("roboteq_driver")
        d = self.declare_parameter
        self.r = d("wheel_radius", 0.10).value
        self.b = d("track_width", 0.535).value
        self.gear = d("gear_ratio", 15.0).value
        self.max_rpm = d("max_motor_rpm", 600.0).value
        self.max_lin = d("max_linear_vel", 0.5).value
        self.max_ang = d("max_angular_vel", 1.0).value
        self.lin_acc = d("linear_accel", 0.5).value
        self.lin_dec = d("linear_decel", 1.0).value
        self.ang_acc = d("angular_accel", 1.0).value
        self.ang_dec = d("angular_decel", 2.0).value
        self.timeout = d("cmd_vel_timeout", 0.25).value
        self.true_rl = d("true_radius_left", self.r).value
        self.true_rr = d("true_radius_right", self.r).value
        self.true_b = d("true_track", self.b).value
        self.max_wheel = self.max_rpm / self.gear * 2.0 * math.pi / 60.0 * self.r

        # state the tests may poke
        self.fault_flags = "none"
        self.motor_flags = "none"
        self.frozen = False          # the vehicle ignores commands (odometry stays alive)
        self.drop_odom = False       # stop publishing /odom
        self.drop_diag = False       # stop publishing /diagnostics
        # simulated vehicle
        self.cmd = (0.0, 0.0)
        self.cmd_time = None
        self.cur_v = self.cur_w = 0.0
        self.th_l = self.th_r = 0.0           # wheel angles (rad), what the encoders see
        self.od_x = self.od_y = self.od_yaw = 0.0
        self.true_x = self.true_y = self.true_yaw = 0.0
        self.true_dl = self.true_dr = 0.0     # distance rolled by each wheel on the ground
        self.last = time.monotonic()
        self.od_v = self.od_w = 0.0

        self.odom_pub = self.create_publisher(Odometry, "odom", 20)
        self.joint_pub = self.create_publisher(JointState, "joint_states", 20)
        self.diag_pub = self.create_publisher(DiagnosticArray, "diagnostics", 10)
        self.create_subscription(Twist, "cmd_vel", self._on_cmd, 10)
        self.create_service(Trigger, "~/reset_odometry", self._reset)
        self.create_service(Trigger, "~/emergency_stop", self._estop)
        self.create_service(Trigger, "~/clear_faults", self._clear)
        self.create_timer(0.01, self._step)
        self.create_timer(0.02, self._publish)
        self.create_timer(0.5, self._diagnostics)

    # ---------------------------------------------------------------- inputs
    def _on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_time = time.monotonic()

    def _reset(self, _req, res):
        self.od_x = self.od_y = self.od_yaw = 0.0
        self.th_l = self.th_r = 0.0
        res.success, res.message = True, "odometry reset"
        return res

    def _estop(self, _req, res):
        self.fault_flags = "EStop"
        self.cur_v = self.cur_w = 0.0
        res.success, res.message = True, "emergency stop sent"
        return res

    def _clear(self, _req, res):
        self.fault_flags = "none"
        self.cur_v = self.cur_w = 0.0
        res.success, res.message = True, "emergency stop release sent"
        return res

    # ---------------------------------------------------------------- dynamics
    def _step(self):
        now = time.monotonic()
        dt = min(0.1, now - self.last)
        self.last = now
        fresh = self.cmd_time is not None and now - self.cmd_time <= self.timeout
        if self.fault_flags != "none" or not fresh or self.frozen:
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
        # closed-loop wheel angular speeds from the driver's nominal geometry
        wl = (self.cur_v - self.cur_w * self.b / 2.0) / self.r
        wr = (self.cur_v + self.cur_w * self.b / 2.0) / self.r
        self.th_l += wl * dt
        self.th_r += wr * dt
        # ground truth: what the wheels really roll over
        dl, dr = self.true_rl * wl * dt, self.true_rr * wr * dt
        self.true_dl += dl
        self.true_dr += dr
        ds, dyaw = (dl + dr) / 2.0, (dr - dl) / self.true_b
        self.true_x += ds * math.cos(self.true_yaw + dyaw / 2.0)
        self.true_y += ds * math.sin(self.true_yaw + dyaw / 2.0)
        self.true_yaw += dyaw
        # odometry as the driver computes it (nominal r, b)
        ods = self.r * (wl + wr) / 2.0 * dt
        odyaw = self.r * (wr - wl) / self.b * dt
        self.od_x += ods * math.cos(self.od_yaw + odyaw / 2.0)
        self.od_y += ods * math.sin(self.od_yaw + odyaw / 2.0)
        self.od_yaw += odyaw
        self.od_v, self.od_w = self.r * (wl + wr) / 2.0, self.r * (wr - wl) / self.b
        self.wl, self.wr = wl, wr

    # ---------------------------------------------------------------- outputs
    def _publish(self):
        if self.drop_odom:
            return
        stamp = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id, o.child_frame_id = "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = self.od_x, self.od_y
        o.pose.pose.orientation.z = math.sin(self.od_yaw / 2.0)
        o.pose.pose.orientation.w = math.cos(self.od_yaw / 2.0)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.od_v, self.od_w
        self.odom_pub.publish(o)
        j = JointState()
        j.header.stamp = stamp
        j.name = ["left_wheel_joint", "right_wheel_joint"]
        j.position = [self.th_l, self.th_r]
        j.velocity = [getattr(self, "wl", 0.0), getattr(self, "wr", 0.0)]
        self.joint_pub.publish(j)

    def _diagnostics(self):
        if self.drop_diag:
            return
        st = DiagnosticStatus()
        st.name, st.hardware_id = "roboteq_driver: motor controller", "fake_roboteq"
        faulted = self.fault_flags != "none"
        st.level = DiagnosticStatus.ERROR if faulted else (
            DiagnosticStatus.WARN if self.motor_flags != "none" else DiagnosticStatus.OK)
        st.message = "controller fault" if faulted else "OK"
        rpm_r = getattr(self, "wr", 0.0) * self.gear * 60.0 / (2.0 * math.pi)
        rpm_l = getattr(self, "wl", 0.0) * self.gear * 60.0 / (2.0 * math.pi)
        kv = {
            "link": "Running", "telemetry_mode": "stream", "count_sample_rate_hz": "100.0",
            "fault_flags": self.fault_flags, "motor_flags_ch1": self.motor_flags,
            "motor_flags_ch2": self.motor_flags, "battery_v": "27.8", "temp_mcu_c": "35",
            "temp_heatsink_1_c": "34", "motor_amps_ch1": f"{1.0 + abs(rpm_r) / 300:.1f}",
            "motor_amps_ch2": f"{1.0 + abs(rpm_l) / 300:.1f}", "motor_rpm_ch1": f"{rpm_r:.0f}",
            "motor_rpm_ch2": f"{rpm_l:.0f}", "bad_lines": "0", "nacks": "0", "odom_glitches": "0",
        }
        st.values = [KeyValue(key=k, value=v) for k, v in kv.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status.append(st)
        self.diag_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = FakeRobot()
    node.get_logger().info("fake robot up (no motor, no serial port). Ctrl+C to stop.")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
