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

"""slam_toolbox haritasini aralikla ve istek uzerine bugunun tarihli klasorune kaydeden dugum.

/map'i dinler; her save_interval saniyede harita son kayittan beri degistiyse root/YYYY-MM-DD/
altina map_HHMMSS.pgm ve .yaml yazar. Duraklatilmis veya duran robotta harita degismedigi icin
dosya birikmez. /mapping/save (std_srvs/Trigger) degismis olsun olmasin hemen kaydeder.
save_posegraph acikken slam_toolbox'a ayni adla .posegraph/.data da yazdirilir; bu dosyalar
haritalamaya sonradan devam etmek icindir.
"""

from datetime import datetime
from typing import Optional

from mapping.map_files import grid_digest, map_base_name, session_directory, write_map
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_toolbox.srv import SerializePoseGraph
from std_srvs.srv import Trigger


class MapAutosave(Node):
    """Son /map mesajini tutar ve aralikla ya da istek uzerine diske yazar."""

    def __init__(self) -> None:
        """Parametreleri, abonelikleri, servisi ve zamanlayiciyi kurar."""
        super().__init__('map_autosave')
        self.root = self.declare_parameter(
            'output_root', '~/agv_ws/maps',
            ParameterDescriptor(description='Haritalarin ana klasoru; icine tarihli klasor acilir')
        ).value
        interval_s = self.declare_parameter(
            'save_interval', 60.0,
            ParameterDescriptor(
                description='Aralikli kayit periyodu [s]; harita degismediyse yazilmaz',
                floating_point_range=[FloatingPointRange(
                    from_value=5.0, to_value=3600.0, step=0.0)])).value
        self.save_posegraph = self.declare_parameter(
            'save_posegraph', True,
            ParameterDescriptor(description='slam_toolbox pose graph dosyasi da yazilsin mi')
        ).value
        self.slam_node = self.declare_parameter(
            'slam_node', 'slam_toolbox',
            ParameterDescriptor(description='slam_toolbox dugum adi')).value
        self.latest: Optional[OccupancyGrid] = None
        self.saved_digest: Optional[str] = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.serialize_client = self.create_client(
            SerializePoseGraph, f'/{self.slam_node}/serialize_map')
        self.create_service(Trigger, '/mapping/save', self.on_save_request)
        self.create_timer(interval_s, self.on_timer)
        self.get_logger().info(
            f'her {interval_s:.0f} s degisen harita {session_directory(self.root, datetime.now())}'
            ' altina kaydedilecek; elle kayit: /mapping/save')

    def on_map(self, message: OccupancyGrid) -> None:
        """Son haritayi saklar.

        Args:
            message: slam_toolbox'in yayinladigi harita.
        """
        self.latest = message

    def on_timer(self) -> None:
        """Harita son kayittan beri degistiyse kaydeder."""
        if self.latest is None:
            return
        info = self.latest.info
        digest = grid_digest(info.width, info.height, self.latest.data)
        if digest != self.saved_digest:
            self.save(digest)

    def on_save_request(self, request: Trigger.Request,
                        response: Trigger.Response) -> Trigger.Response:
        """Haritayi istek uzerine, degismemis olsa da kaydeder.

        Args:
            request: Bos istek.
            response: Doldurulacak cevap.

        Returns:
            success ve yazilan dosyanin yolu ya da hata.
        """
        if self.latest is None:
            response.success = False
            response.message = '/map henuz gelmedi'
            return response
        info = self.latest.info
        response.message = self.save(grid_digest(info.width, info.height, self.latest.data))
        response.success = True
        return response

    def save(self, digest: str) -> str:
        """Son haritayi tarihli klasore yazar ve pose graph'i ister.

        Args:
            digest: Kaydedilen haritanin ozeti; sonraki aralikli kayitta karsilastirilir.

        Returns:
            Yazilan YAML dosyasinin yolu.
        """
        now = datetime.now()
        info = self.latest.info
        directory = session_directory(self.root, now)
        base_name = map_base_name(now)
        yaml_path = write_map(
            directory, base_name, info.width, info.height, self.latest.data,
            info.resolution, (info.origin.position.x, info.origin.position.y))
        self.saved_digest = digest
        self.get_logger().info(f'harita kaydedildi: {yaml_path}')
        if self.save_posegraph:
            self.request_posegraph(directory, base_name)
        return yaml_path

    def request_posegraph(self, directory: str, base_name: str) -> None:
        """slam_toolbox'tan pose graph'i bloklamadan yazmasini ister.

        Args:
            directory: Hedef klasor.
            base_name: Uzantisiz dosya adi; slam_toolbox .posegraph ve .data ekler.
        """
        if not self.serialize_client.service_is_ready():
            self.get_logger().warning('serialize_map servisi yok, pose graph yazilmadi')
            return
        request = SerializePoseGraph.Request()
        request.filename = f'{directory}/{base_name}'
        self.serialize_client.call_async(request)


def main() -> None:
    """Dugumu calistirir."""
    rclpy.init()
    node = MapAutosave()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
