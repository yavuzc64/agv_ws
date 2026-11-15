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

"""Harita editoru web sunucusunu calistiran ince ROS 2 dugumu."""

from pathlib import Path
import threading

from ament_index_python.packages import get_package_share_directory
from map_editor.api import EditorApi
from map_editor.core.store import MapStore
from map_editor.http_server import create_server
from rcl_interfaces.msg import IntegerRange, ParameterDescriptor
import rclpy
from rclpy.node import Node

MAX_TCP_PORT = 65535


class MapEditorNode(Node):
    """Parametreleri okur, HTTP sunucusunu ayri is parcaciginda calistirir.

    Su an ROS konulari ve servisleri kullanilmaz; dugum, launch ve parametre
    altyapisini ortak tutmak ve ileride Nav2 harita yukleme servisini cagirmak icindir.
    """

    def __init__(self, **kwargs) -> None:
        """Parametreleri bildirir ve sunucuyu baslatir.

        Args:
            kwargs: rclpy Node argumanlari (testte parameter_overrides).
        """
        super().__init__('map_editor', **kwargs)
        maps_dir = self.declare_parameter(
            'maps_dir', '~/agv_ws/maps',
            ParameterDescriptor(description='Harita kok klasoru; ~ acilir')).value
        bind_address = self.declare_parameter(
            'bind_address', '0.0.0.0',
            ParameterDescriptor(description='Dinlenecek adres; 0.0.0.0 tum aglar')).value
        port = self.declare_parameter(
            'port', 8080,
            ParameterDescriptor(
                description='HTTP portu; 0 bos port secer',
                integer_range=[IntegerRange(from_value=0, to_value=MAX_TCP_PORT, step=1)],
            )).value
        web_root = self.declare_parameter(
            'web_root', '',
            ParameterDescriptor(
                description='Statik dosya klasoru; bos ise paketin share/web')).value
        nav2_params_file = self.declare_parameter(
            'nav2_params_file', '',
            ParameterDescriptor(
                description='Robot profili icin Nav2 param dosyasi; bos ise form/yukleme')).value
        if not web_root:
            web_root = str(Path(get_package_share_directory('map_editor')) / 'web')

        store = MapStore(Path(maps_dir))
        self.server = create_server(
            EditorApi(store, nav2_params_file), Path(web_root), bind_address, port)
        self.port = self.server.server_address[1]
        self._thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self._thread.start()
        self.get_logger().info(
            'Harita editoru: http://%s:%d  (haritalar: %s)'
            % (bind_address, self.port, store.maps_dir))

    def stop_server(self) -> None:
        """HTTP sunucusunu durdurur ve soketi kapatir."""
        self.server.shutdown()
        self.server.server_close()
        self._thread.join()


def main(args: list[str] | None = None) -> None:
    """Dugumu Ctrl+C gelene kadar calistirir.

    Args:
        args: rclpy komut satiri argumanlari.
    """
    rclpy.init(args=args)
    node = MapEditorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_server()
        node.destroy_node()
        rclpy.try_shutdown()
