import os
import socket
import threading
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from udp_teleop import agvproto
from udp_teleop.udp_teleop_node import UdpTeleopNode

KEY = b"k" * 40


@pytest.fixture()
def rig(tmp_path):
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = "91"
    keyfile = tmp_path / "key"
    keyfile.write_bytes(KEY)
    rclpy.init(args=["--ros-args", "-p", "udp_port:=0", "-p", "bind_address:=127.0.0.1",
                     "-p", f"key_path:={keyfile}"])
    node = UdpTeleopNode()
    listener = Node("udp_teleop_test_listener")
    got = []
    listener.create_subscription(Twist, "cmd_vel", lambda m: got.append((time.time(), m)), 50)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(listener)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    class Rig:
        def send(self, seq, enable, throttle, turn, boost=False, key=KEY):
            sock.sendto(agvproto.pack(key, seq, enable, throttle, turn, boost),
                        ("127.0.0.1", node.port))

        def last(self):
            return got[-1][1] if got else None

        got_list = got

    yield Rig()
    ex.shutdown()
    th.join(timeout=2)
    node.destroy_node()
    listener.destroy_node()
    rclpy.shutdown()
    sock.close()


def wait_for(pred, timeout=2.0):
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(0.01)
    return pred()


def test_arms_drives_and_stops_when_packets_stop(rig):
    seq = int(time.time() * 1000)
    for i in range(5):                                   # stick at rest: arm
        rig.send(seq + i, True, 0, 0)
        time.sleep(0.02)
    for i in range(5, 25):                               # full forward at 50 Hz
        rig.send(seq + i, True, 1000, 0)
        time.sleep(0.02)
    assert rig.last().linear.x == pytest.approx(0.40)
    assert rig.last().angular.z == pytest.approx(0.0)
    # stop sending: within the 0.25 s timeout the output must be zero, and stay zero
    assert wait_for(lambda: rig.last().linear.x == 0.0, 1.0)
    time.sleep(0.2)
    assert rig.last().linear.x == 0.0


def test_forged_and_wrong_key_packets_are_ignored(rig):
    seq = int(time.time() * 1000)
    for i in range(5):
        rig.send(seq + i, True, 0, 0, key=b"x" * 40)     # wrong key: never arms
        time.sleep(0.02)
    for i in range(5, 15):
        rig.send(seq + i, True, 1000, 0, key=b"x" * 40)
        time.sleep(0.02)
    assert all(m.linear.x == 0.0 for _, m in rig.got_list)
    assert rig.got_list, "idle zero command should still be published"
