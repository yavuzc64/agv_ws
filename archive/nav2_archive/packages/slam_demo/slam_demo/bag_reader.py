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

"""Oturum bag'ini hesaba hazir numpy dizilerine cevirir."""

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Dict, List

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

from .metrics import PoseSeries

TOPICS = ['/scan', '/wheel_odom', '/tf', '/rosout']
NANOSECONDS_PER_SECOND = 1e9
SELF_HIT_RANGE_M = 0.60
"""Govde yansimasi aranan mesafe [m]; govde yaklasik 60x60 cm, lidar on tarafta."""
DROP_MARKERS = ('dropping', 'Failed to compute odom pose')
"""slam_toolbox'in taramayi isleyemedigini gosteren log parcalari."""


@dataclass
class BagData:
    """Bag'den okunan olcum dizileri.

    Attributes:
        scan_recv_s: /scan kayit anlari [s].
        scan_stamp_s: /scan damgalari [s].
        scan_time_s: Son mesajin scan_time degeri [s].
        range_max_m: Son mesajin range_max degeri [m].
        beam_counts: Gorulen farkli isin sayilari.
        near_beam_fraction: Isin basina yakin okuma orani (govde yansimasi icin).
        wheel_recv_s: /wheel_odom kayit anlari [s].
        odom_base: odom -> base_link dizisi.
        map_odom: map -> odom dizisi.
        dropped_scans: Dusen tarama log sayisi.
    """

    scan_recv_s: np.ndarray
    scan_stamp_s: np.ndarray
    scan_time_s: float
    range_max_m: float
    beam_counts: List[int]
    near_beam_fraction: np.ndarray
    wheel_recv_s: np.ndarray
    odom_base: PoseSeries
    map_odom: PoseSeries
    dropped_scans: int


@dataclass
class _Collector:
    """Okuma sirasinda biriken ham listeler."""

    scan_recv: List[float] = field(default_factory=list)
    scan_stamp: List[float] = field(default_factory=list)
    scan_time: float = 0.0
    range_max: float = 0.0
    beam_counts: List[int] = field(default_factory=list)
    near_counts: np.ndarray = field(default_factory=lambda: np.zeros(0))
    wheel_recv: List[float] = field(default_factory=list)
    odom_base: List[List[float]] = field(default_factory=list)
    map_odom: List[List[float]] = field(default_factory=list)
    dropped: int = 0


def _stamp_s(stamp) -> float:
    """Mesaj damgasini saniyeye cevirir.

    Args:
        stamp: builtin_interfaces/Time.

    Returns:
        Zaman [s].
    """
    return stamp.sec + stamp.nanosec / NANOSECONDS_PER_SECOND


def _yaw_from_quaternion(rotation) -> float:
    """Kuaterniyondan z ekseni acisini cikarir.

    Args:
        rotation: geometry_msgs/Quaternion.

    Returns:
        Yaw [rad].
    """
    # Standart ZYX Euler donusumunun yaw terimi.
    return math.atan2(
        2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
    )


def _add_scan(store: _Collector, msg, recv_s: float) -> None:
    """Tarama mesajini biriktirir.

    Args:
        store: Biriken veriler.
        msg: sensor_msgs/LaserScan.
        recv_s: Kayit ani [s].
    """
    store.scan_recv.append(recv_s)
    store.scan_stamp.append(_stamp_s(msg.header.stamp))
    store.scan_time = msg.scan_time
    store.range_max = msg.range_max
    ranges = np.asarray(msg.ranges, dtype=float)
    if ranges.size not in store.beam_counts:
        store.beam_counts.append(ranges.size)
    if store.near_counts.size != ranges.size:
        store.near_counts = np.zeros(ranges.size)
    with np.errstate(invalid='ignore'):
        store.near_counts += (ranges >= msg.range_min) & (ranges < SELF_HIT_RANGE_M)


def _add_tf(store: _Collector, msg, recv_s: float) -> None:
    """Haritalamayla ilgili TF baglarini biriktirir.

    Args:
        store: Biriken veriler.
        msg: tf2_msgs/TFMessage.
        recv_s: Kayit ani [s].
    """
    for item in msg.transforms:
        link = (item.header.frame_id.lstrip('/'), item.child_frame_id.lstrip('/'))
        if link == ('odom', 'base_link'):
            target = store.odom_base
        elif link == ('map', 'odom'):
            target = store.map_odom
        else:
            continue
        translation = item.transform.translation
        yaw = _yaw_from_quaternion(item.transform.rotation)
        target.append([recv_s, translation.x, translation.y, yaw])


def _to_series(rows: List[List[float]]) -> PoseSeries:
    """Satir listesini poz dizisine cevirir.

    Args:
        rows: [zaman, x, y, yaw] satirlari.

    Returns:
        Zamana gore sirali poz dizisi.
    """
    table = np.asarray(rows, dtype=float).reshape(-1, 4)
    table = table[np.argsort(table[:, 0], kind='stable')]
    return PoseSeries(table[:, 0], table[:, 1], table[:, 2], table[:, 3])


def read_bag(bag_path: Path) -> BagData:
    """Bag'i okur ve olcum dizilerini cikarir.

    Args:
        bag_path: Bag klasoru.

    Returns:
        Olcum dizileri.
    """
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=''),
        rosbag2_py.ConverterOptions('cdr', 'cdr'),
    )
    types: Dict[str, type] = {
        info.name: get_message(info.type) for info in reader.get_all_topics_and_types()
        if info.name in TOPICS
    }
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    store = _Collector()
    while reader.has_next():
        topic, raw, recv_ns = reader.read_next()
        msg = deserialize_message(raw, types[topic])
        recv_s = recv_ns / NANOSECONDS_PER_SECOND
        if topic == '/scan':
            _add_scan(store, msg, recv_s)
        elif topic == '/wheel_odom':
            store.wheel_recv.append(recv_s)
        elif topic == '/tf':
            _add_tf(store, msg, recv_s)
        elif any(marker in msg.msg for marker in DROP_MARKERS):
            store.dropped += 1
    scans = max(len(store.scan_recv), 1)
    return BagData(
        np.asarray(store.scan_recv), np.asarray(store.scan_stamp), store.scan_time,
        store.range_max, store.beam_counts, store.near_counts / scans,
        np.asarray(store.wheel_recv), _to_series(store.odom_base), _to_series(store.map_odom),
        store.dropped,
    )
