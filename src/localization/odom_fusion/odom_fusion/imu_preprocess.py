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

"""EKF girisi icin IMU on isleme dugumu: base_link yaw hizi, cevrimici bias ve olcek.

D455 jiroskobunu base_link eksenine cevirir (imu_source.ImuSource), arac tekerlek
odometrisine gore duruyorken bias'i izler, duzeltilmis yaw hizini kovaryansiyla birlikte
`imu/yaw_rate` konusuna yazar. Tekerlek odometrisi kesilirse (e-stop motoru ve surucuyu keser)
`odom_offline` konusuna sifir hiz yazar ki EKF son hiz tahminiyle kaymasin; veri akarken bu konuya
yayin yoktur. EKF imu/yaw_rate'i imu0, odom_offline'i odom1 olarak okur:

    ros2 run odom_fusion imu_preprocess --ros-args --params-file imu_preprocess.yaml
"""

from typing import Optional

from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64

from .bias_tracker import StationaryBiasTracker
from .frames import Vector
from .imu_source import ImuSource

ODOM_STALE_S = 0.5
"""Tekerlek odometrisi bundan eskiyse arac duruyor sayilmaz (bias guncellenmez) [s]."""

UNUSED_AXIS_VARIANCE = 1.0e3
"""EKF'nin kullanmadigi eksenlerin kovaryansi [(rad/s)^2]; kullanilmadigini belirtir."""


class ImuPreprocessNode(ImuSource):
    """Duzeltilmis yaw hizi akisini uretir ve duragan bias'i izler."""

    def __init__(self) -> None:
        """Parametreleri, abonelikleri ve yayincilari kurar."""
        super().__init__('imu_preprocess')

        def declare(name: str, default: object, description: str) -> object:
            return self.declare_parameter(
                name, default, ParameterDescriptor(description=description)).value

        initial_bias = float(declare(
            'gyro_bias_z', 0.0, 'Baslangic yaw hizi bias [rad/s]; duragan olcumden'))
        self.scale = float(declare('gyro_scale_z', 1.0, 'Yaw olcegi; (hiz - bias) ile carpilir'))
        self.variance = float(declare(
            'gyro_variance', 1.5e-5,
            'EKF icin yaw hizi varyansi [(rad/s)^2]; olculen ornek gurultusu + olcek payi'))
        self.track_bias = bool(declare(
            'track_bias', True, 'Arac duruyorken bias cevrimici guncellensin mi'))
        self.still_linear = float(declare(
            'still_linear_mps', 1.0e-3, 'Bu hizin altinda arac duruyor sayilir [m/s]'))
        self.still_angular = float(declare(
            'still_angular_rad_s', 1.0e-3, 'Bu yaw hizinin altinda arac duruyor sayilir [rad/s]'))
        odom_topic = str(declare('odom_topic', '/wheel_odom', 'Tekerlek odometrisi konusu'))
        self.tracker = StationaryBiasTracker(
            initial_bias=initial_bias,
            prior_s=float(declare('bias_prior_s', 10.0, 'Baslangic bias agirligi [s]')),
            time_constant_s=float(declare(
                'bias_time_constant_s', 60.0, 'Bias ortalamasinin zaman sabiti [s]')),
            hold_s=float(declare('bias_hold_s', 1.5, 'Durduktan sonra bekleme [s]')),
            max_deviation=float(declare(
                'bias_max_deviation', 0.02, 'Okuma bias tan bu kadar saparsa atlanir [rad/s]')))
        self._still = False
        self._odom_time = None
        self.create_subscription(Odometry, odom_topic, self._on_odom, 20)
        self.imu_pub = self.create_publisher(Imu, 'imu/yaw_rate', 50)
        self.bias_pub = self.create_publisher(Float64, 'imu/gyro_bias', 10)
        self.create_timer(0.5, self._publish_bias)
        self.offline_after_s = float(declare(
            'offline_after_s', 0.3, 'Tekerlek verisi bu kadar gelmezse sifir hiz yayinlanir [s]'))
        self.offline_variance = float(declare(
            'offline_variance', 1.0e-7, 'Sifir hiz mesajinin vx ve wz varyansi'))
        self.offline_pub = self.create_publisher(Odometry, 'odom_offline', 2)
        self.create_timer(0.1, self._publish_offline)
        self.hold_timeout_s = float(declare(
            'hold_timeout_s', 0.3, 'odom_hold bu kadar gelmezse teker hizi yine serbest [s]'))
        self.hold_variance = float(declare(
            'hold_variance', 1.0e-6, 'Tutma sirasinda sifir ileri hizin varyansi [(m/s)^2]'))
        self._hold_time = None
        self.create_subscription(Bool, 'odom_hold', self._on_hold, 10)
        self.get_logger().info(
            f'baslangic bias={initial_bias:+.6f} rad/s, olcek={self.scale:.5f}, '
            f'varyans={self.variance:.2e}, bias izleme={"acik" if self.track_bias else "kapali"}')

    def _on_odom(self, msg: Odometry) -> None:
        """Tekerlek hizindan arac duruyor mu bilgisini gunceller."""
        twist = msg.twist.twist
        self._still = (abs(twist.linear.x) < self.still_linear
                       and abs(twist.linear.y) < self.still_linear
                       and abs(twist.angular.z) < self.still_angular)
        self._odom_time = self.get_clock().now()
        if self._is_held():
            self._publish_hold()

    def _on_hold(self, msg: Bool) -> None:
        """Kurtarmada patinaj bildirimini saklar."""
        self._hold_time = self.get_clock().now() if msg.data else None

    def _is_held(self) -> bool:
        """Tutma istegi tazeyse True verir."""
        if self._hold_time is None:
            return False
        age_s = (self.get_clock().now() - self._hold_time).nanoseconds * 1e-9
        return age_s < self.hold_timeout_s

    def _publish_hold(self) -> None:
        """Her teker mesajina karsi sifir ileri hiz verir; donmeyi jiroskoba birakir.

        Dar varyansli sifir, patinaj yapan tekerin ileri hizini EKF'de bastirir. E-stop'taki
        sifir hizdan farki donme ekseninin kullanilmamasidir (genis varyans).
        """
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        covariance = [0.0] * 36
        covariance[0] = covariance[7] = self.hold_variance
        covariance[35] = UNUSED_AXIS_VARIANCE
        msg.twist.covariance = covariance
        self.offline_pub.publish(msg)

    def _is_still(self) -> bool:
        """Odometri tazeyse ve hiz sifirsa True verir."""
        if self._odom_time is None:
            return False
        age_s = (self.get_clock().now() - self._odom_time).nanoseconds * 1e-9
        return self._still and age_s < ODOM_STALE_S

    def _publish_offline(self) -> None:
        """Tekerlek verisi kesikse EKF'ye dar kovaryansli sifir hiz verir; akarken yayin yok."""
        if self._odom_time is None:
            return
        age_s = (self.get_clock().now() - self._odom_time).nanoseconds * 1e-9
        if age_s < self.offline_after_s:
            return
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        covariance = [0.0] * 36
        covariance[0] = covariance[7] = covariance[35] = self.offline_variance
        msg.twist.covariance = covariance
        self.offline_pub.publish(msg)

    def _publish_bias(self) -> None:
        """Guncel bias'i hata ayiklama icin yayinlar."""
        self.bias_pub.publish(Float64(data=self.tracker.bias))

    def on_sample(self, stamp: float, gyro: Vector, msg: Imu) -> None:
        """Bias'i gunceller ve duzeltilmis Imu mesajini yayinlar."""
        if self.track_bias:
            self.tracker.update(stamp, gyro[2], self._is_still())
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.base_frame
        out.angular_velocity.x, out.angular_velocity.y = gyro[0], gyro[1]
        out.angular_velocity.z = (gyro[2] - self.tracker.bias) * self.scale
        out.orientation_covariance[0] = -1.0
        out.linear_acceleration_covariance[0] = -1.0
        out.angular_velocity_covariance[0] = UNUSED_AXIS_VARIANCE
        out.angular_velocity_covariance[4] = UNUSED_AXIS_VARIANCE
        out.angular_velocity_covariance[8] = self.variance
        self.imu_pub.publish(out)


def main(args: Optional[list] = None) -> None:
    """Dugumu baslatir; Ctrl+C ile durur."""
    rclpy.init(args=args)
    node = ImuPreprocessNode()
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
