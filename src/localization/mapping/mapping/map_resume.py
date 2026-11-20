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

"""Kayitli bir pose graph'i yukleyip ayni haritaya yazmaya devam ettiren dugum.

Hata ya da kapanis sonrasi eski bir kayittan devam icin: RViz'de "2D Pose Estimate" ile robotun
o haritadaki yerini isaretle. Dugum /initialpose geldiginde slam_toolbox/deserialize_map'i
START_AT_GIVEN_POSE ile cagirir: graf yuklenir, ilk tarama verilen pozun cevresinde eslenir ve
slam_toolbox ayni grafa eklemeye devam eder. Yukleme oturum basina bir kez yapilir.
"""

from typing import Optional

from geometry_msgs.msg import PoseWithCovarianceStamped
from mapping.map_files import find_latest_posegraph, yaw_from_quaternion
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from slam_toolbox.srv import DeserializePoseGraph


class MapResume(Node):
    """/initialpose bekler ve pose graph'i o pozdan baslatir."""

    def __init__(self) -> None:
        """Parametreleri, aboneligi ve istemciyi kurar."""
        super().__init__('map_resume')
        root = self.declare_parameter(
            'output_root', '~/agv_ws/maps',
            ParameterDescriptor(description='Haritalarin ana klasoru')).value
        requested = self.declare_parameter(
            'posegraph', 'latest',
            ParameterDescriptor(
                description='Uzantisiz pose graph yolu veya latest (en yeni kayit)')).value
        slam_node = self.declare_parameter(
            'slam_node', 'slam_toolbox',
            ParameterDescriptor(description='slam_toolbox dugum adi')).value
        self.posegraph: Optional[str] = (
            find_latest_posegraph(root) if requested == 'latest' else requested)
        self.loaded = False
        self.client = self.create_client(DeserializePoseGraph, f'/{slam_node}/deserialize_map')
        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 1)
        if self.posegraph is None:
            self.get_logger().error(f'{root} altinda .posegraph + .data cifti yok')
        else:
            self.get_logger().info(
                f'{self.posegraph} yuklenecek; RViz 2D Pose Estimate ile robotun yerini isaretle')

    def on_initial_pose(self, message: PoseWithCovarianceStamped) -> None:
        """Ilk poz tahminiyle pose graph'i yukler.

        Args:
            message: RViz 2D Pose Estimate, map cercevesinde base_link pozu.
        """
        if self.loaded or self.posegraph is None:
            return
        if not self.client.service_is_ready():
            self.get_logger().warning('deserialize_map servisi yok, slam_toolbox calisiyor mu')
            return
        pose = message.pose.pose
        request = DeserializePoseGraph.Request()
        request.filename = self.posegraph
        request.match_type = DeserializePoseGraph.Request.START_AT_GIVEN_POSE
        request.initial_pose.x = pose.position.x
        request.initial_pose.y = pose.position.y
        request.initial_pose.theta = yaw_from_quaternion(pose.orientation.z, pose.orientation.w)
        self.loaded = True
        self.client.call_async(request)
        self.get_logger().info(
            f'{self.posegraph} yuklendi: x={request.initial_pose.x:.2f} '
            f'y={request.initial_pose.y:.2f} yaw={request.initial_pose.theta:.2f}; '
            'slam_toolbox ayni haritaya eklemeye devam eder')


def main() -> None:
    """Dugumu calistirir."""
    rclpy.init()
    node = MapResume()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
