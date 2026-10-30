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

"""Kalibrasyonda aday geometriyle odometri yayinlar: /joint_states -> /calibration/wheel/odom.

Ana zincire (/wheel_odom, EKF, TF) dokunmaz ve TF yayinlamaz. Sol/sag yaricap ve iz genisligi
calisirken `ros2 param set` ile degistirilir; RViz'de /wheel_odom ile yan yana cizilebilir.

    ros2 run odom_calibration wheel_calibration --ros-args -p wheel_radius_left:=0.0985
"""

import math
import os
from typing import List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
import yaml

from .wheel_integrator import WheelIntegrator

FALLBACK_GEOMETRY = (0.10, 0.535)
"""robot.yaml okunamazsa kullanilan (wheel_radius, track_width) [m]."""

GEOMETRY_PARAMS = ('wheel_radius_left', 'wheel_radius_right', 'track_width')
"""Calisirken degistirilebilen, pozitif olmasi gereken geometri parametreleri."""


def default_geometry() -> Tuple[float, float]:
    """robot.yaml'daki (wheel_radius, track_width) degerlerini verir.

    Returns:
        Tekerlek yaricapi ve iz genisligi [m]; dosya okunamazsa bilinen varsayilanlar.
    """
    try:
        share = get_package_share_directory('description')
        with open(os.path.join(share, 'config', 'robot.yaml')) as f:
            geometry = yaml.safe_load(f)['geometry']
        return float(geometry['wheel_radius']), float(geometry['track_width'])
    except (PackageNotFoundError, OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        return FALLBACK_GEOMETRY


class WheelCalibrationNode(Node):
    """Tekerlek acilarindan aday geometriyle poz uretip /calibration/wheel/odom'a yazar."""

    def __init__(self) -> None:
        """Parametreleri, abonelik, yayinci ve sifirlama servisini kurar."""
        super().__init__('wheel_calibration')
        radius, track = default_geometry()

        def declare(name: str, default: object, description: str) -> object:
            return self.declare_parameter(
                name, default, ParameterDescriptor(description=description)).value

        left = declare('wheel_radius_left', radius, 'Aday sol tekerlek yaricapi [m]')
        right = declare('wheel_radius_right', radius, 'Aday sag tekerlek yaricapi [m]')
        width = declare('track_width', track, 'Aday iz genisligi [m]')
        window = declare('twist_window', 0.05, 'Hiz ortalama penceresi [s]; 0 ham hiz')
        self.left_joint = declare('left_wheel_joint', 'left_wheel_joint', 'Sol eklem adi')
        self.right_joint = declare('right_wheel_joint', 'right_wheel_joint', 'Sag eklem adi')
        self.odom_frame = declare('odom_frame', 'odom', 'Mesajin frame_id degeri')
        self.base_frame = declare('base_frame', 'base_link', 'Mesajin child_frame_id degeri')
        self.integrator = WheelIntegrator(left, right, width, window)

        self.pub = self.create_publisher(Odometry, 'calibration/wheel/odom', 20)
        self.create_subscription(JointState, 'joint_states', self._on_joint, 50)
        self.create_service(Trigger, '~/reset', self._on_reset)
        self.add_on_set_parameters_callback(self._on_parameters)
        self.get_logger().info(
            f'aday geometri: r_sol={left:.5f} r_sag={right:.5f} iz={width:.4f} m '
            '(TF yayinlanmaz; yalnizca /calibration/wheel/odom)')

    def _on_parameters(self, params: List[Parameter]) -> SetParametersResult:
        """Geometri parametrelerini dogrular ve gecerliyse entegratore uygular."""
        for p in params:
            if p.name in GEOMETRY_PARAMS and not (isinstance(p.value, float) and p.value > 0.0):
                return SetParametersResult(
                    successful=False, reason=f'{p.name} must be a float greater than 0')
        for p in params:
            if p.name == 'wheel_radius_left':
                self.integrator.radius_left = p.value
            elif p.name == 'wheel_radius_right':
                self.integrator.radius_right = p.value
            elif p.name == 'track_width':
                self.integrator.track_width = p.value
        return SetParametersResult(successful=True)

    def _on_reset(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Pozu sifirlar; sonraki /joint_states ornegi yeni taban olur."""
        self.integrator.reset()
        res.success, res.message = True, 'calibration odometry reset'
        return res

    def _on_joint(self, msg: JointState) -> None:
        """Eklem acisi mesajindan pozu ilerletir ve yayinlar."""
        angles = self._wheel_angles(msg)
        if angles is None:
            self.get_logger().warn(
                f'joint_states icinde {self.left_joint}/{self.right_joint} yok',
                throttle_duration_sec=5.0)
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.integrator.update(stamp, angles[0], angles[1]):
            self._publish(msg)

    def _wheel_angles(self, msg: JointState) -> Optional[Tuple[float, float]]:
        """Mesajdan (sol, sag) tekerlek acisini [rad] ayiklar; eklem yoksa None."""
        if self.left_joint not in msg.name or self.right_joint not in msg.name:
            return None
        left = msg.position[msg.name.index(self.left_joint)]
        right = msg.position[msg.name.index(self.right_joint)]
        return left, right

    def _publish(self, source: JointState) -> None:
        """Entegratorun anlik pozunu ve hizini Odometry olarak yayinlar."""
        it = self.integrator
        o = Odometry()
        o.header.stamp = source.header.stamp
        o.header.frame_id, o.child_frame_id = self.odom_frame, self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = it.x, it.y
        o.pose.pose.orientation.z = math.sin(it.yaw / 2.0)
        o.pose.pose.orientation.w = math.cos(it.yaw / 2.0)
        o.twist.twist.linear.x, o.twist.twist.angular.z = it.v, it.w
        self.pub.publish(o)


def main(args: Optional[list] = None) -> None:
    """Dugumu baslatir; Ctrl+C ile durur."""
    rclpy.init(args=args)
    node = WheelCalibrationNode()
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
