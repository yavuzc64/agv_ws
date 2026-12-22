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

"""Duzeltilmis IMU akisi: /calibration/imu/data ve /calibration/imu/yaw (ana IMU'ya dokunmaz).

Aci hizi base_link eksenine cevrilir, bias cikarilir, olcek uygulanir. Ana IMU topic'i ve EKF
etkilenmez. Degerler imu_calibration bias/scale komutlarinin onerdigi parametrelerdir:

    ros2 run imu_calibration imu_calibration_node --ros-args -p gyro_bias_z:=0.0031
"""

from typing import List, Optional

from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from .frames import Vector
from .imu_source import ImuSource


class ImuCalibrationNode(ImuSource):
    """Bias ve olcek duzeltmeli yaw hizini yayinlar ve yaw'i entegre eder."""

    def __init__(self) -> None:
        """Parametreleri, yayincilari ve sifirlama servisini kurar."""
        super().__init__('imu_calibration')

        def declare(name: str, default: object, description: str) -> object:
            return self.declare_parameter(
                name, default, ParameterDescriptor(description=description)).value

        self.bias = float(declare('gyro_bias_z', 0.0, 'Yaw hizi bias [rad/s]; cikarilir'))
        self.scale = float(declare('gyro_scale_z', 1.0, 'Yaw olcegi; (hiz - bias) ile carpilir'))
        self.variance = float(declare(
            'gyro_variance', 0.01, 'Yaw hizi gurultu varyansi [(rad/s)^2]; kovaryansa yazilir'))
        self.data_pub = self.create_publisher(Imu, 'calibration/imu/data', 50)
        self.yaw_pub = self.create_publisher(Float64, 'calibration/imu/yaw', 50)
        self.create_service(Trigger, '~/reset_yaw', self._on_reset)
        self.add_on_set_parameters_callback(self._on_parameters)
        self._yaw = 0.0
        self._last: Optional[tuple] = None
        self.get_logger().info(
            f'duzeltme: bias={self.bias:+.6f} rad/s, olcek={self.scale:.5f} '
            f'(giris {self.get_parameter("imu_topic").value}; '
            'yalnizca /calibration/imu/* yayinlanir)')

    def _on_parameters(self, params: List[Parameter]) -> SetParametersResult:
        """Bias, olcek ve varyansi dogrular ve uygular."""
        for p in params:
            if p.name in ('gyro_bias_z', 'gyro_scale_z', 'gyro_variance') and not isinstance(
                    p.value, float):
                return SetParametersResult(successful=False, reason=f'{p.name} must be a float')
            if p.name == 'gyro_variance' and p.value <= 0.0:
                return SetParametersResult(successful=False, reason='gyro_variance must be > 0')
        for p in params:
            if p.name == 'gyro_bias_z':
                self.bias = p.value
            elif p.name == 'gyro_scale_z':
                self.scale = p.value
            elif p.name == 'gyro_variance':
                self.variance = p.value
        return SetParametersResult(successful=True)

    def _on_reset(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Entegre yaw'i sifirlar."""
        self._yaw = 0.0
        self._last = None
        res.success, res.message = True, 'integrated yaw reset'
        return res

    def on_sample(self, stamp: float, gyro: Vector, msg: Imu) -> None:
        """Duzeltilmis Imu mesajini yayinlar ve yaw'i trapezle entegre eder."""
        rate = (gyro[2] - self.bias) * self.scale
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.base_frame
        out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = (
            gyro[0], gyro[1], rate)
        out.orientation_covariance[0] = -1.0
        out.linear_acceleration_covariance[0] = -1.0
        for i in (0, 4, 8):
            out.angular_velocity_covariance[i] = self.variance
        self.data_pub.publish(out)
        if self._last is not None and stamp > self._last[0]:
            self._yaw += (rate + self._last[1]) / 2.0 * (stamp - self._last[0])
        self._last = (stamp, rate)
        self.yaw_pub.publish(Float64(data=self._yaw))


def main(args: Optional[list] = None) -> None:
    """Dugumu baslatir; Ctrl+C ile durur."""
    rclpy.init(args=args)
    node = ImuCalibrationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
