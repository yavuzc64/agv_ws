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

"""GECICI DEMO: slam_toolbox'in duraklatma servisini idempotent bir arayuze ceviren kopru.

slam_toolbox/pause_new_measurements durumu ayarlamaz, tersine cevirir; gercek durum
paused_new_measurements parametresindedir (2026-11-08 sahte veriyle dogrulandi). Bu dugum
/mapping/set_paused (std_srvs/SetBool) ile istenen durumu kurar: once okur, farkliysa cevirir,
sonra tekrar okuyup dogrular. Durumu /mapping/state'e (mapping, paused, unknown) yayinlar; kol
dugumu isigi buradan boyar. Asil haritalama paketi geldiginde silinecek; arayuz korunacak.
"""

import threading
import time
from typing import Optional, Tuple

from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, ParameterType
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.client import Client
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from slam_toolbox.srv import Pause
from std_msgs.msg import String
from std_srvs.srv import SetBool

MAPPING_ACTIVE = 'mapping'
MAPPING_PAUSED = 'paused'
MAPPING_UNKNOWN = 'unknown'
"""Durum degerleri; gamepad_udp_sender/light_logic.py ile ayni olmali."""
PAUSE_PARAMETER = 'paused_new_measurements'


def state_name(paused: Optional[bool]) -> str:
    """Duraklatma bilgisini /mapping/state degerine cevirir.

    Args:
        paused: True duraklatilmis, False haritaliyor, None bilinmiyor.

    Returns:
        mapping, paused veya unknown.
    """
    if paused is None:
        return MAPPING_UNKNOWN
    return MAPPING_PAUSED if paused else MAPPING_ACTIVE


def needs_toggle(current_paused: bool, want_paused: bool) -> bool:
    """Istenen duruma gecmek icin cevirme gerekiyor mu.

    Args:
        current_paused: slam_toolbox'in su anki durumu.
        want_paused: Istenen durum.

    Returns:
        Durumlar farkliysa True.
    """
    return current_paused != want_paused


class MappingPause(Node):
    """slam_toolbox duraklatma durumunu okur, yayinlar ve istenene getirir."""

    def __init__(self) -> None:
        """Parametreleri, istemcileri, servisi ve yayinciyi kurar."""
        super().__init__('mapping_pause')
        slam_node = self._declare_string('slam_node', 'slam_toolbox', 'slam_toolbox dugum adi')
        rate_hz = self._declare_float('rate', 2.0, 'Durum okuma ve yayin sikligi [Hz]', 0.5, 20.0)
        self.call_timeout_s = self._declare_float(
            'call_timeout', 1.0, 'slam_toolbox servis cevabi icin en uzun bekleme [s]', 0.1, 10.0)
        # Uc okuma ust uste cevapsiz kalirsa durum bilinmiyor sayilir; tek kayip yanilsama yapmaz.
        self.state_timeout_s = self._declare_float(
            'state_timeout', 1.5, 'Son basarili okumadan bu kadar sonra durum bilinmiyor [s]',
            0.2, 30.0)
        group = ReentrantCallbackGroup()
        self.parameters_client = self.create_client(
            GetParameters, f'/{slam_node}/get_parameters', callback_group=group)
        self.pause_client = self.create_client(
            Pause, f'/{slam_node}/pause_new_measurements', callback_group=group)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_publisher = self.create_publisher(String, '/mapping/state', qos)
        self.create_service(SetBool, '/mapping/set_paused', self.on_set_paused,
                            callback_group=group)
        self.lock = threading.Lock()
        self.request_lock = threading.Lock()
        self.paused: Optional[bool] = None
        self.read_s = 0.0
        self.poll_future: Optional[Future] = None
        self.poll_start_s = 0.0
        self.create_timer(1.0 / rate_hz, self.on_timer, callback_group=group)
        self.get_logger().info(
            f'kopru hazir: /{slam_node} <-> /mapping/set_paused, /mapping/state')

    def _declare_float(self, name: str, default: float, description: str, low: float,
                       high: float) -> float:
        """Ondalik parametreyi aralikla tanimlar.

        Args:
            name: Parametre adi.
            default: Varsayilan deger.
            description: ASCII Turkce aciklama.
            low: Alt sinir.
            high: Ust sinir.

        Returns:
            Gecerli deger.
        """
        descriptor = ParameterDescriptor(
            description=description,
            floating_point_range=[FloatingPointRange(from_value=low, to_value=high, step=0.0)])
        return self.declare_parameter(name, default, descriptor).value

    def _declare_string(self, name: str, default: str, description: str) -> str:
        """Metin parametresini tanimlar.

        Args:
            name: Parametre adi.
            default: Varsayilan deger.
            description: ASCII Turkce aciklama.

        Returns:
            Gecerli deger.
        """
        return self.declare_parameter(
            name, default, ParameterDescriptor(description=description)).value

    def on_timer(self) -> None:
        """Durumu bloklamadan okumaya baslatir ve son bilinen durumu yayinlar."""
        now_s = time.monotonic()
        stuck = self.poll_future
        if stuck is not None and now_s - self.poll_start_s > self.call_timeout_s:
            # slam_toolbox istegin ortasinda olduyse cevap hic gelmez; istek birakilir.
            self.parameters_client.remove_pending_request(stuck)
            self.poll_future = None
        if self.poll_future is None and self.parameters_client.service_is_ready():
            self.poll_start_s = now_s
            future = self.parameters_client.call_async(self._pause_query())
            self.poll_future = future
            future.add_done_callback(self._on_poll_done)
        self.publish_state()

    def _on_poll_done(self, future: Future) -> None:
        """Arka plan okumasinin sonucunu saklar.

        Args:
            future: GetParameters cevabi.
        """
        if self.poll_future is future:
            self.poll_future = None
        self._store(self._parse_paused(future.result()))

    @staticmethod
    def _pause_query() -> GetParameters.Request:
        """Duraklatma parametresini soran istegi kurar.

        Returns:
            GetParameters istegi.
        """
        return GetParameters.Request(names=[PAUSE_PARAMETER])

    @staticmethod
    def _parse_paused(response: Optional[GetParameters.Response]) -> Optional[bool]:
        """Parametre okuma cevabindan duraklatma durumunu cikarir.

        Args:
            response: Servis cevabi; yoksa None.

        Returns:
            Duraklatilmis mi; parametre yoksa veya bool degilse None.
        """
        if response is None or len(response.values) != 1:
            return None
        value = response.values[0]
        if value.type != ParameterType.PARAMETER_BOOL:
            return None
        return value.bool_value

    def _store(self, paused: Optional[bool]) -> None:
        """Basarili okumayi zaman damgasiyla saklar.

        Args:
            paused: Okunan durum; None ise saklanmaz.
        """
        if paused is None:
            return
        with self.lock:
            self.paused = paused
            self.read_s = time.monotonic()

    def current_paused(self) -> Optional[bool]:
        """Son okumayi verir; eskidiyse None.

        Returns:
            Duraklatilmis mi; bilinmiyorsa None.
        """
        with self.lock:
            if self.paused is None or time.monotonic() - self.read_s > self.state_timeout_s:
                return None
            return self.paused

    def publish_state(self) -> None:
        """Gecerli durumu /mapping/state'e yayinlar."""
        self.state_publisher.publish(String(data=state_name(self.current_paused())))

    def _wait(self, client: Client, request: object) -> Optional[object]:
        """Servisi cagirir ve en fazla call_timeout kadar cevap bekler.

        Yalnizca coklu is parcacikli yurutucude, servis geri cagrisi icinden kullanilir;
        cevap baska bir is parcaciginda islenir.

        Args:
            client: Servis istemcisi.
            request: Istek.

        Returns:
            Cevap; servis yoksa veya zaman asildiysa None.
        """
        if not client.service_is_ready():
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self.call_timeout_s):
            client.remove_pending_request(future)
            return None
        return future.result()

    def on_set_paused(self, request: SetBool.Request,
                      response: SetBool.Response) -> SetBool.Response:
        """Haritalamayi istenen duruma getirir; zaten oradaysa bir sey yapmaz.

        Args:
            request: data True duraklat, False devam.
            response: Doldurulacak cevap.

        Returns:
            success ve aciklama.
        """
        want = bool(request.data)
        # Eszamanli iki istek ayni durumu okuyup iki kez cevirirse ters duruma dusulur.
        with self.request_lock:
            response.success, response.message = self._apply(want)
        self.publish_state()
        self.get_logger().info(f'istek {state_name(want)}: {response.message}')
        return response

    def _apply(self, want: bool) -> Tuple[bool, str]:
        """Oku, gerekirse cevir, tekrar oku ve dogrula.

        Args:
            want: Istenen duraklatma durumu.

        Returns:
            (basarili mi, aciklama).
        """
        current = self._parse_paused(self._wait(self.parameters_client, self._pause_query()))
        if current is None:
            return False, 'slam_toolbox durumu okunamadi'
        self._store(current)
        if not needs_toggle(current, want):
            return True, f'zaten {state_name(want)}'
        if self._wait(self.pause_client, Pause.Request()) is None:
            return False, 'slam_toolbox duraklatma servisi cevap vermedi'
        after = self._parse_paused(self._wait(self.parameters_client, self._pause_query()))
        self._store(after)
        if after != want:
            return False, f'dogrulanamadi, durum: {state_name(after)}'
        return True, state_name(want)


def main() -> None:
    """Dugumu coklu is parcacikli yurutucuyle calistirir."""
    rclpy.init()
    node = MappingPause()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
