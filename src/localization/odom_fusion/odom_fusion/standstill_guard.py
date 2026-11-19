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

"""Durus kilidi: teker verisi kesilince EKF'ye sifir hiz verir, konum sabit kalir.

/wheel_odom aynen /wheel_odom/guarded'a gecer. E-stop motoru ve Roboteq surucusunu birlikte
kestiginde /wheel_odom susar; EKF o zaman yalniz jiroskopla ve son ileri hiz tahminiyle ilerler ve
poz kayar. Bu dugum veri stale_timeout_s boyunca gelmezse hold_rate_hz ile dar kovaryansli sifir
hiz yayinlar (sifir hiz guncellemesi). Veri geri gelince yeniden aynen gecirir.
"""

import time
from typing import Optional

from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from .standstill import StandstillHold, zero_twist_covariance


class StandstillGuardNode(Node):
    """Teker odometrisini geciren, kesilince sifir hiz ureten dugum."""

    def __init__(self) -> None:
        """Parametreleri, abonelikleri, yayincilari ve zamanlayiciyi kurar."""
        super().__init__('standstill_guard')

        def declare(name: str, default: object, description: str) -> object:
            return self.declare_parameter(
                name, default, ParameterDescriptor(description=description)).value

        input_topic = str(declare('input_topic', '/wheel_odom', 'Tekerlek odometrisi girdisi'))
        output_topic = str(declare(
            'output_topic', '/wheel_odom/guarded', 'EKF (ya da slip_gate) girdisi'))
        self.odom_frame = str(declare('odom_frame', 'odom', 'Sifir hiz mesajinin cercevesi'))
        self.base_frame = str(declare('base_frame', 'base_link', 'Sifir hiz cocuk cercevesi'))
        stale_timeout_s = float(declare(
            'stale_timeout_s', 0.3, 'Teker verisi bu kadar gelmezse tutma baslar [s]'))
        hold_rate_hz = float(declare('hold_rate_hz', 20.0, 'Tutarken yayin hizi [Hz]'))
        self.covariance = zero_twist_covariance(
            float(declare('forward_variance', 1.0e-6, 'Sifir hizda vx varyansi [m^2/s^2]')),
            float(declare('yaw_rate_variance', 1.0e-6, 'Sifir hizda wz varyansi [rad^2/s^2]')),
            float(declare('other_variance', 1.0e-3, 'Diger kosegen varyanslari')))
        self.hold = StandstillHold(stale_timeout_s, time.monotonic())
        self.was_holding: Optional[bool] = None
        self.odom_pub = self.create_publisher(Odometry, output_topic, 20)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.holding_pub = self.create_publisher(Bool, 'standstill_guard/holding', latched)
        self.create_subscription(Odometry, input_topic, self._on_odom, 20)
        self.create_timer(1.0 / hold_rate_hz, self._on_timer)
        self.get_logger().info(
            f'{input_topic} -> {output_topic}; {stale_timeout_s:g} s veri yoksa sifir hiz')

    def _on_odom(self, msg: Odometry) -> None:
        """Teker odometrisini aynen gecirir.

        Args:
            msg: Surucunun odometrisi.
        """
        self.hold.on_odom(time.monotonic())
        self.odom_pub.publish(msg)

    def _on_timer(self) -> None:
        """Veri bayatsa sifir hiz yayinlar; tutma durumu degisince bildirir."""
        is_holding = self.hold.is_holding(time.monotonic())
        if is_holding != self.was_holding:
            self.was_holding = is_holding
            self.holding_pub.publish(Bool(data=is_holding))
            if is_holding:
                self.get_logger().warning("teker verisi yok: EKF'ye sifir hiz veriliyor")
            else:
                self.get_logger().info('teker verisi geldi: odometri aynen geciyor')
        if is_holding:
            self.odom_pub.publish(self._zero_odometry())

    def _zero_odometry(self) -> Odometry:
        """Dar kovaryansli sifir hiz mesaji kurar.

        Returns:
            Sifir twist'li odometri.
        """
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.twist.covariance = self.covariance
        return msg


def main(args: Optional[list] = None) -> None:
    """Dugumu baslatir; Ctrl+C ile durur.

    Args:
        args: Komut satiri argumanlari; None ise sys.argv.
    """
    rclpy.init(args=args)
    node = StandstillGuardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
