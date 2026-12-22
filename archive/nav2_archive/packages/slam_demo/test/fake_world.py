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

"""Sahte dunya: ters monte lidar ve olcek hatali tekerlek odometrisi, donanim gerektirmez."""

import argparse
import math
import time
from typing import Tuple

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

LASER_X_M = 0.25
ODOM_SCALE = 1.02
"""Odometrinin gercek yola gore olcek hatasi; analiz bunu bulmalidir."""
BEAM_COUNT = 1081
ANGLE_MIN_RAD = -2.356
ANGLE_MAX_RAD = 2.356
RANGE_MAX_M = 30.0
SPEED_MPS = 0.3
TURN_RAD_S = 0.6
LEGS_M = (3.0, 1.5, 3.0, 1.5)
START_XY_M = (1.5, 1.2)
# Asimetrik oda: aynalanan tarama eslesemesin diye.
WALLS = (
    ((0, 0), (8, 0)), ((8, 0), (8, 5)), ((8, 5), (3, 5)), ((3, 5), (3, 3.5)),
    ((3, 3.5), (0, 3.5)), ((0, 3.5), (0, 0)), ((5, 2), (6, 2)), ((6, 2), (6, 3)),
    ((6, 3), (5, 3)), ((5, 3), (5, 2)),
)


def raycast(x_m: float, y_m: float, yaw_rad: float) -> np.ndarray:
    """Ters monte lidarin mesafelerini duvarlara isin atarak hesaplar.

    Args:
        x_m: Lidar x [m].
        y_m: Lidar y [m].
        yaw_rad: Robot yaw [rad].

    Returns:
        Isin basina mesafe [m].
    """
    # Ters montajda lidar acisi a, robot cercevesinde -a yonune bakar.
    world = yaw_rad - np.linspace(ANGLE_MIN_RAD, ANGLE_MAX_RAD, BEAM_COUNT)
    direction = np.stack([np.cos(world), np.sin(world)], axis=1)
    ranges = np.full(BEAM_COUNT, RANGE_MAX_M)
    for start, end in WALLS:
        edge = np.subtract(end, start)
        offset = np.subtract(start, (x_m, y_m))
        denominator = direction[:, 0] * edge[1] - direction[:, 1] * edge[0]
        with np.errstate(divide='ignore', invalid='ignore'):
            distance = (offset[0] * edge[1] - offset[1] * edge[0]) / denominator
            along = (offset[0] * direction[:, 1] - offset[1] * direction[:, 0]) / denominator
        hit = (distance > 0) & (along >= 0) & (along <= 1) & np.isfinite(distance)
        ranges[hit] = np.minimum(ranges[hit], distance[hit])
    return ranges


def true_motion(elapsed_s: float) -> Tuple[float, float, float, float, float]:
    """Dikdortgen rotadaki gercek poz ve hizi verir.

    Args:
        elapsed_s: Baslangictan beri gecen sure [s].

    Returns:
        x [m], y [m], yaw [rad], ileri hiz [m/s], donus hizi [rad/s].
    """
    x_m, y_m = START_XY_M
    yaw_rad = 0.0
    remaining = elapsed_s
    while True:
        for leg_m in LEGS_M:
            duration = leg_m / SPEED_MPS
            if remaining < duration:
                travelled = remaining * SPEED_MPS
                return (x_m + travelled * math.cos(yaw_rad), y_m + travelled * math.sin(yaw_rad),
                        yaw_rad, SPEED_MPS, 0.0)
            x_m += leg_m * math.cos(yaw_rad)
            y_m += leg_m * math.sin(yaw_rad)
            remaining -= duration
            duration = (math.pi / 2.0) / TURN_RAD_S
            if remaining < duration:
                return x_m, y_m, yaw_rad + remaining * TURN_RAD_S, 0.0, TURN_RAD_S
            yaw_rad += math.pi / 2.0
            remaining -= duration


class FakeWorld(Node):
    """Robotun surucu ve lidar arayuzlerini taklit eder."""

    def __init__(self) -> None:
        """Yayincilari ve zamanlayicilari kurar."""
        super().__init__('fake_world')
        self._scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self._odom = self.create_publisher(Odometry, '/wheel_odom', 50)
        self._tf = TransformBroadcaster(self)
        self._static = StaticTransformBroadcaster(self)
        self._start = time.monotonic()
        self._last = 0.0
        self._pose = [0.0, 0.0, 0.0]
        static = TransformStamped()
        static.header.stamp = self.get_clock().now().to_msg()
        static.header.frame_id = 'base_link'
        static.child_frame_id = 'laser_link'
        static.transform.translation.x = LASER_X_M
        # x ekseni etrafinda 180 derece: kuaterniyon (1, 0, 0, 0).
        static.transform.rotation.x = 1.0
        static.transform.rotation.w = 0.0
        self._static.sendTransform(static)
        self.create_timer(0.02, self._publish_odom)
        self.create_timer(0.1, self._publish_scan)

    def _publish_odom(self) -> None:
        """Olcek hatali odometriyi entegre edip TF ve topic olarak yayinlar."""
        now = time.monotonic() - self._start
        step = now - self._last
        self._last = now
        _, _, _, speed, turn = true_motion(now)
        self._pose[0] += ODOM_SCALE * speed * step * math.cos(self._pose[2])
        self._pose[1] += ODOM_SCALE * speed * step * math.sin(self._pose[2])
        self._pose[2] += turn * step
        stamp = self.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = self._pose[0]
        transform.transform.translation.y = self._pose[1]
        transform.transform.rotation.z = math.sin(self._pose[2] / 2.0)
        transform.transform.rotation.w = math.cos(self._pose[2] / 2.0)
        self._tf.sendTransform(transform)
        odom = Odometry()
        odom.header = transform.header
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self._pose[0]
        odom.pose.pose.position.y = self._pose[1]
        odom.pose.pose.orientation = transform.transform.rotation
        self._odom.publish(odom)

    def _publish_scan(self) -> None:
        """Gercek pozdan taramayi uretip yayinlar."""
        x_m, y_m, yaw_rad, _, _ = true_motion(time.monotonic() - self._start)
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_link'
        msg.angle_min = ANGLE_MIN_RAD
        msg.angle_max = ANGLE_MAX_RAD
        msg.angle_increment = (ANGLE_MAX_RAD - ANGLE_MIN_RAD) / (BEAM_COUNT - 1)
        msg.scan_time = 0.1
        msg.range_min = 0.02
        msg.range_max = RANGE_MAX_M
        laser_x = x_m + LASER_X_M * math.cos(yaw_rad)
        laser_y = y_m + LASER_X_M * math.sin(yaw_rad)
        msg.ranges = raycast(laser_x, laser_y, yaw_rad).astype(np.float32).tolist()
        self._scan.publish(msg)


def main() -> None:
    """Sahte dunyayi verilen sure calistirir."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, required=True, help='sure [s]')
    args = parser.parse_args()
    rclpy.init()
    node = FakeWorld()
    end = time.monotonic() + args.duration
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
