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

"""Kovaryansi sifir yayinlayan odometriye sabit kovaryans ekleyip yeniden yayinlar."""

from typing import List, Optional

from nav_msgs.msg import Odometry
from odom_covariance_relay.covariance import build_covariance
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node

DEFAULT_POSE_DIAGONAL = [0.01, 0.01, 1.0e6, 1.0e6, 1.0e6, 0.02]
DEFAULT_TWIST_DIAGONAL = [0.01, 1.0e6, 1.0e6, 1.0e6, 1.0e6, 0.02]


class OdomCovarianceRelay(Node):
    """Giris odometrisinin kovaryanslarini parametrelerdeki sabit degerlerle degistirir.

    rf2o gibi kaynaklar kovaryansi sifir yazar; robot_localization sifir varyansi 1e-9'a
    cevirip kaynaga asiri guvenir. Bu dugum EKF'ye gercekci bir belirsizlik verir.
    """

    def __init__(self) -> None:
        """Parametreleri okur, abone ve yayinciyi kurar."""
        super().__init__('odom_covariance_relay')
        input_topic = self.declare_parameter(
            'input_topic', '/odom_rf2o',
            ParameterDescriptor(description='Kovaryansi eklenecek odometri topic adi')).value
        output_topic = self.declare_parameter(
            'output_topic', '/odom_rf2o_cov',
            ParameterDescriptor(description='Kovaryansli odometri topic adi')).value
        self._pose_covariance = self._read_covariance(
            'pose_covariance_diagonal', DEFAULT_POSE_DIAGONAL,
            'Poz varyanslari x,y,z,roll,pitch,yaw (birim karesi)')
        self._twist_covariance = self._read_covariance(
            'twist_covariance_diagonal', DEFAULT_TWIST_DIAGONAL,
            'Hiz varyanslari vx,vy,vz,wx,wy,wz (birim karesi)')
        self._publisher = self.create_publisher(Odometry, output_topic, 10)
        self.create_subscription(Odometry, input_topic, self._on_odometry, 10)

    def _read_covariance(self, name: str, default: List[float], description: str) -> List[float]:
        """Kose gen parametresini okuyup 36 elemanli matrise cevirir."""
        values = self.declare_parameter(
            name, default, ParameterDescriptor(description=description)).value
        return build_covariance(values)

    def _on_odometry(self, message: Odometry) -> None:
        """Gelen mesajin kovaryanslarini degistirip yayinlar."""
        message.pose.covariance = self._pose_covariance
        message.twist.covariance = self._twist_covariance
        self._publisher.publish(message)


def main(args: Optional[List[str]] = None) -> None:
    """Dugumu calistirir."""
    rclpy.init(args=args)
    node = OdomCovarianceRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
