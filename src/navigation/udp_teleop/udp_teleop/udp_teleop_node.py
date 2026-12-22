"""ROS 2 node: signed UDP joystick packets in, geometry_msgs/Twist on cmd_vel out."""
import os
import socket
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from udp_teleop import agvproto
from udp_teleop.teleop_logic import Params, Teleop


class UdpTeleopNode(Node):
    def __init__(self):
        super().__init__("udp_teleop")
        d = Params()
        self.declare_parameter("udp_port", agvproto.DEFAULT_PORT)
        self.declare_parameter("bind_address", "0.0.0.0")
        self.declare_parameter("allow_ip", "")
        self.declare_parameter("key_path", agvproto.KEY_PATH)
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("publish_idle_zero", True)
        self.declare_parameter("normal_speed", d.normal_speed)
        self.declare_parameter("boost_factor", d.boost_factor)
        self.declare_parameter("hard_limit", d.hard_limit)
        self.declare_parameter("turn_factor", d.turn_factor)
        self.declare_parameter("arm_threshold", d.arm_threshold)
        self.declare_parameter("timeout", d.timeout)
        self.declare_parameter("link_hold_s", d.link_hold_s)
        self.declare_parameter("track_width", d.track_width)

        g = self.get_parameter
        params = Params(
            normal_speed=g("normal_speed").value, boost_factor=g("boost_factor").value,
            hard_limit=g("hard_limit").value, turn_factor=g("turn_factor").value,
            arm_threshold=int(g("arm_threshold").value), timeout=g("timeout").value,
            link_hold_s=g("link_hold_s").value, track_width=g("track_width").value)
        self.teleop = Teleop(params)       # raises ValueError on inconsistent limits
        self.allow_ip = g("allow_ip").value
        self.publish_idle_zero = g("publish_idle_zero").value
        self.key = agvproto.load_key(os.path.expanduser(g("key_path").value))

        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.state = "LINK LOST"
        self.dropped = 0

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((g("bind_address").value, int(g("udp_port").value)))
        self.sock.settimeout(0.1)
        self.port = self.sock.getsockname()[1]

        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_timer(1.0 / float(g("rate").value), self.on_timer)
        self.thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.thread.start()
        self.get_logger().info(
            f"listening on UDP {g('bind_address').value}:{self.port}, publishing cmd_vel "
            f"(normal {params.normal_speed} m/s, boost x{params.boost_factor}, "
            f"timeout {params.timeout} s)")

    def receive_loop(self):
        while not self.stop_event.is_set():
            try:
                data, addr = self.sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            if self.allow_ip and addr[0] != self.allow_ip:
                continue
            pkt = agvproto.unpack(self.key, data)
            if pkt is None:
                self.dropped += 1       # bad signature, format or version: dropped silently
                continue
            seq, enable, boost, throttle, turn = pkt
            with self.lock:
                self.teleop.on_packet(time.monotonic(), seq, enable, boost, throttle, turn)

    def on_timer(self):
        with self.lock:
            v, w, state = self.teleop.command(time.monotonic())
        if state != self.state:
            self.get_logger().info(state)
            self.state = state
        if state in ("LINK LOST", "DISARMED") and not self.publish_idle_zero:
            return
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.pub.publish(msg)

    def destroy_node(self):
        self.stop_event.set()
        try:
            self.sock.close()
        except OSError:
            pass
        self.thread.join(timeout=1.0)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = UdpTeleopNode()
    except (ValueError, OSError, SystemExit) as e:
        rclpy.logging.get_logger("udp_teleop").fatal(str(e))
        rclpy.try_shutdown()
        raise SystemExit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # One last explicit stop so a subscriber does not coast on the final command.
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
