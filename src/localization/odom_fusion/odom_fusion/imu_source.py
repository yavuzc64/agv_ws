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

"""IMU abonesi: her jiroskop olcumunu TF ile base_link eksenine cevirip alt sinifa verir."""

from typing import Dict, Optional

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from tf2_ros import ConnectivityException, ExtrapolationException, LookupException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from .frames import Quaternion, rotate_by_quaternion, Vector

DEFAULT_IMU_TOPIC = '/camera/camera/imu'
"""D455 birlesik IMU topic'i (realsense2_camera, unite_imu_method: 2)."""


class ImuSource(Node):
    """IMU'ya abone olur; jiroskobu base_frame eksenine cevirip on_sample'a verir."""

    def __init__(self, name: str, imu_topic: str = DEFAULT_IMU_TOPIC,
                 base_frame: str = 'base_link') -> None:
        """Abonelik ve TF dinleyicisini kurar.

        Args:
            name: Dugum adi.
            imu_topic: IMU topic'i.
            base_frame: Aci hizinin donusturulecegi cerceve.
        """
        super().__init__(name)
        self.base_frame = self.declare_parameter('base_frame', base_frame).value
        topic = self.declare_parameter('imu_topic', imu_topic).value
        self.samples = 0
        self._rotations: Dict[str, Quaternion] = {}
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self.create_subscription(Imu, topic, self._on_imu, qos_profile_sensor_data)

    def _rotation_from(self, frame: str) -> Optional[Quaternion]:
        """Verilen cerceveden base_frame'e donusumun kuaterniyonunu verir; TF yoksa None.

        Donusum sabit (statik) oldugu icin ilk basarili aramadan sonra onbellege alinir.
        """
        if frame in self._rotations:
            return self._rotations[frame]
        try:
            tf = self._tf_buffer.lookup_transform(self.base_frame, frame, Time())
        except (LookupException, ConnectivityException, ExtrapolationException) as error:
            self.get_logger().warn(
                f'TF {self.base_frame} <- {frame} yok ({error}); kamera ve robot_state_publisher '
                'calisiyor mu?', throttle_duration_sec=5.0)
            return None
        q = tf.transform.rotation
        self._rotations[frame] = (q.x, q.y, q.z, q.w)
        self.get_logger().info(f'TF {self.base_frame} <- {frame} alindi')
        return self._rotations[frame]

    def _on_imu(self, msg: Imu) -> None:
        """Olcumu base_frame eksenine cevirir ve on_sample'i cagirir."""
        q = self._rotation_from(msg.header.frame_id)
        if q is None:
            return
        gyro = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.samples += 1
        self.on_sample(stamp, rotate_by_quaternion(q, gyro), msg)

    def on_sample(self, stamp: float, gyro: Vector, msg: Imu) -> None:
        """Her olcum icin cagrilir (alt sinif ezer).

        Args:
            stamp: Olcum zamani [s].
            gyro: base_frame ekseninde (x, y, z) aci hizi [rad/s]; z yaw hizidir.
            msg: Ham Imu mesaji.
        """
