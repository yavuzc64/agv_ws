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

"""Bag tekrarinda /wheel_odom'dan odom -> base_link TF'i uretir.

Kayittaki /tf canli slam_toolbox'in map -> odom'unu da tasidigi icin tekrarda oynatilmaz; surucunun
TF'inin yerine bu dugum gecer. Yalnizca replay.launch.py kullanir.
"""

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTfRelay(Node):
    """Odometri mesajinin pozunu ayni damgayla TF olarak yayinlar."""

    def __init__(self) -> None:
        """Yayinci ve aboneligi kurar."""
        super().__init__('odom_tf_relay')
        self._broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/wheel_odom', self._on_odom, 50)

    def _on_odom(self, msg: Odometry) -> None:
        """Gelen pozu TF'e cevirir.

        Args:
            msg: Tekerlek odometrisi.
        """
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self._broadcaster.sendTransform(transform)


def main() -> None:
    """Dugumu calistirir."""
    rclpy.init()
    node = OdomTfRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
