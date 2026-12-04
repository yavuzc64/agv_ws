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

"""Patinaj kapisi: tekerlek odometrisinin kovaryansini jiroskoba gore uyarlar.

/wheel_odom ile /imu/yaw_rate yaw hizlarini karsilastirir. Normalde tekerlek yaw hizi ve ileri
hiz icin olculen kovaryansi yazar; patinaj algilanirsa kovaryansi buyutur, boylece EKF o sirada
tekerlege guvenmez. Cikis /wheel_odom/adaptive; EKF bunu odom0 olarak okur (localization
launch'inda adaptive:=true).

health_topic verilirse (launch'ta lidar_vx:=true) ileri hiz, agv_motion_health'in lidarla olctugu
patinaj esigi astiginda duzeltilir; olcum yoksa, gecersizse ya da eskiyse teker hizi aynen gecer.
yaw_gate_enabled false iken kovaryanslara dokunulmaz.
"""

from collections import deque
from typing import Deque, Optional, Tuple

from agv_nav_msgs.msg import MotionHealth
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64

from .lidar_correction import LidarSlipCorrection
from .slip_detector import mean_between, SlipDetector

YAW_RATE_COV_INDEX = 35
"""6x6 twist kovaryansinda yaw hizi (wz) kosegen indeksi."""

FORWARD_COV_INDEX = 0
"""6x6 twist kovaryansinda ileri hiz (vx) kosegen indeksi."""

IMU_HISTORY_S = 1.0
"""IMU orneklerinin tutuldugu sure [s]."""


class SlipGateNode(Node):
    """Tekerlek odometrisinin kovaryansini patinaja gore ayarlayan dugum."""

    def __init__(self) -> None:
        """Parametreleri, abonelikleri ve yayincilari kurar."""
        super().__init__('slip_gate')

        def declare(name: str, default: object, description: str) -> object:
            return self.declare_parameter(
                name, default, ParameterDescriptor(description=description)).value

        input_topic = str(declare('input_topic', '/wheel_odom', 'Tekerlek odometrisi girdisi'))
        output_topic = str(declare(
            'output_topic', '/wheel_odom/adaptive', 'Kovaryansi uyarlanmis odometri cikisi'))
        imu_topic = str(declare('imu_topic', '/imu/yaw_rate', 'Duzeltilmis jiroskop yaw hizi'))
        self.gyro_window_s = float(declare(
            'gyro_window_s', 0.05, 'Jiroskop ortalama penceresi; surucu twist ile ayni [s]'))
        self.max_imu_age_s = float(declare(
            'max_imu_age_s', 0.2, 'IMU bundan eskiyse kapi karar vermez, mesaj aynen gecer [s]'))
        self.base_wz_variance = float(declare(
            'base_wz_variance', 1.2e-4,
            'Normal durumda yazilan yaw hizi varyansi; 0 ise surucununki korunur'))
        self.base_vx_variance = float(declare(
            'base_vx_variance', 0.0, 'Normal durumda yazilan ileri hiz varyansi; 0 ise korunur'))
        self.wz_factor = float(declare('wz_factor', 100.0, 'Patinajda yaw hizi varyans carpani'))
        self.vx_factor = float(declare(
            'vx_factor', 10.0, 'Patinajda ileri hiz varyans carpani (tahmin, sahada dogrulanir)'))
        self.detector = SlipDetector(
            window_mean_sigma=float(declare(
                'window_mean_sigma', 0.0081,
                'Normalde tekerlek-jiroskop yaw hizi farkinin pencere ortalamasi std [rad/s]')),
            window_s=float(declare('window_s', 0.2, 'Farkin ortalama penceresi [s]')),
            nis_on=float(declare('nis_on', 36.0, 'Patinaj baslama esigi (NIS)')),
            nis_off=float(declare('nis_off', 6.0, 'Patinaj bitis esigi (NIS)')),
            hold_off_s=float(declare('hold_off_s', 0.3, 'Bitis icin bekleme [s]')))
        self.yaw_gate_enabled = bool(declare(
            'yaw_gate_enabled', True, 'Yaw farkina gore kovaryans uyarlama'))
        health_topic = str(declare(
            'health_topic', '', 'agv_motion_health cikisi; bos = lidar duzeltmesi kapali'))
        self.correction = LidarSlipCorrection(
            min_slip_mps=float(declare(
                'lidar_min_slip', 0.08, 'Teker-lidar farki bunu asinca duzeltilir [m/s]')),
            max_age_s=float(declare('lidar_max_age_s', 0.2, 'Lidar olcumu en fazla bu yasta [s]')),
            min_wheel_mps=float(declare(
                'lidar_min_wheel_speed', 0.02, 'Teker bundan yavassa duzeltilmez [m/s]')))
        self._imu: Deque[Tuple[float, float]] = deque()
        if health_topic:
            self.create_subscription(MotionHealth, health_topic, self._on_health, 10)
        if self.yaw_gate_enabled:
            self.create_subscription(Imu, imu_topic, self._on_imu, 50)
        self.create_subscription(Odometry, input_topic, self._on_odom, 20)
        self.odom_pub = self.create_publisher(Odometry, output_topic, 20)
        self.slip_pub = self.create_publisher(Bool, 'slip_gate/slipping', 10)
        self.nis_pub = self.create_publisher(Float64, 'slip_gate/nis', 10)
        self.get_logger().info(
            f'{input_topic} -> {output_topic}; NIS esigi {self.detector.nis_on}, '
            f'yaw varyansi {self.base_wz_variance:.2e} x {self.wz_factor:g} patinajda')

    def _on_imu(self, msg: Imu) -> None:
        """Yaw hizi orneklerini kisa bir gecmise ekler."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._imu.append((stamp, msg.angular_velocity.z))
        while self._imu and self._imu[0][0] < stamp - IMU_HISTORY_S:
            self._imu.popleft()

    def _on_health(self, msg: MotionHealth) -> None:
        """Lidarla olculen patinaji saklar."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.correction.update(stamp, msg.r_slip, msg.v_ref_valid)

    def _gyro_rate(self, stamp: float) -> Optional[float]:
        """Odometri zamanina denk gelen jiroskop ortalamasi; veri taze degilse None."""
        if not self._imu or stamp - self._imu[-1][0] > self.max_imu_age_s:
            return None
        return mean_between(self._imu, stamp - self.gyro_window_s, stamp)

    def _adapt(self, msg: Odometry, is_slipping: bool) -> Odometry:
        """Mesajin twist kovaryansini yazar ya da buyutur (mesaj yerinde degisir)."""
        out = msg
        cov = list(out.twist.covariance)
        for index, base, factor in ((YAW_RATE_COV_INDEX, self.base_wz_variance, self.wz_factor),
                                    (FORWARD_COV_INDEX, self.base_vx_variance, self.vx_factor)):
            value = base if base > 0.0 else cov[index]
            cov[index] = value * (factor if is_slipping else 1.0)
        out.twist.covariance = cov
        return out

    def _on_odom(self, msg: Odometry) -> None:
        """Ileri hizi duzeltir, kovaryansi ayarlar ve odometriyi yeniden yayinlar."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        msg.twist.twist.linear.x = self.correction.apply(stamp, msg.twist.twist.linear.x)
        gyro = self._gyro_rate(stamp) if self.yaw_gate_enabled else None
        if gyro is None:
            self.odom_pub.publish(msg)
            return
        is_slipping = self.detector.update(stamp, msg.twist.twist.angular.z - gyro)
        self.odom_pub.publish(self._adapt(msg, is_slipping))
        self.slip_pub.publish(Bool(data=is_slipping))
        self.nis_pub.publish(Float64(data=self.detector.nis))


def main(args: Optional[list] = None) -> None:
    """Dugumu baslatir; Ctrl+C ile durur."""
    rclpy.init(args=args)
    node = SlipGateNode()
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
