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

"""Dugum testi: kol yokken imzali durdurma paketleri gider, haritalama durumu okunur."""

import os
from pathlib import Path
import socket
import time
from typing import Iterator, List, Tuple

from gamepad_udp_sender.gamepad_sender_node import GamepadSenderNode
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from udp_teleop import agvproto

KEY = b'k' * 40


@pytest.fixture()
def receiver() -> Iterator[socket.socket]:
    """Paketleri yakalayan yerel UDP soketi."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    sock.settimeout(0.002)
    yield sock
    sock.close()


def start_node(tmp_path: Path, port: int, extra: Tuple[str, ...] = ()) -> GamepadSenderNode:
    """Gercek kol aramayan, verilen porta gonderen bir dugum kurar."""
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_DOMAIN_ID'] = '91'
    key_file = tmp_path / 'key'
    key_file.write_bytes(KEY)
    rclpy.init(args=['--ros-args', '-p', f'target_port:={port}', '-p', f'key_path:={key_file}',
                     '-p', 'device_name:=no such gamepad', *extra])
    return GamepadSenderNode()


def collect_packets(node: GamepadSenderNode, sock: socket.socket,
                    duration_s: float) -> List[tuple]:
    """Dugumu calistirip gelen paketleri cozer."""
    packets = []
    end = time.monotonic() + duration_s
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
        try:
            data, _ = sock.recvfrom(256)
        except socket.timeout:
            continue
        packets.append(agvproto.unpack(KEY, data))
    return packets


def test_sends_signed_stop_packets_without_gamepad(tmp_path: Path,
                                                   receiver: socket.socket) -> None:
    """Kol yokken 50 Hz civarinda, sira numarasi artan durdurma paketleri gider."""
    node = start_node(tmp_path, receiver.getsockname()[1])
    try:
        packets = collect_packets(node, receiver, 0.5)
        node.shut_down()
        packets += collect_packets(node, receiver, 0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    assert len(packets) >= 20
    assert all(packet is not None for packet in packets)
    assert all(packet[1:] == (False, False, 0, 0) for packet in packets)
    sequences = [packet[0] for packet in packets]
    assert sequences == sorted(set(sequences))


def test_unknown_code_name_is_rejected(tmp_path: Path) -> None:
    """Yanlis yazilmis tus adi dugumu baslatmaz."""
    with pytest.raises(ValueError):
        start_node(tmp_path, 9, ('-p', 'enable_button:=BTN_R1'))
    rclpy.shutdown()


def test_mapping_state_is_read_and_goes_stale(tmp_path: Path) -> None:
    """Kopru durumu okunur; mesaj kesilince durum bilinmiyor olur, profil kapanmaz."""
    node = start_node(tmp_path, 9, ('-p', 'mapping_state_timeout:=0.5'))
    helper = rclpy.create_node('mapping_state_helper')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = helper.create_publisher(String, '/mapping/state', qos)
    try:
        assert node.current_mapping_state(time.monotonic()) is None
        publisher.publish(String(data='paused'))
        end = time.monotonic() + 3.0
        while node.mapping_state is None and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            rclpy.spin_once(helper, timeout_sec=0.0)
        assert node.current_mapping_state(time.monotonic()) == 'paused'
        assert node.current_mapping_state(time.monotonic() + 1.0) == 'unknown'
        node._handle_mapping_request(True, time.monotonic())
        assert node.pending_request is None
    finally:
        helper.destroy_node()
        node.shut_down()
        node.destroy_node()
        rclpy.shutdown()
