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

"""PLC'nin ana isik, buzzer ve heartbeat cikislarini ROS konularindan suren dugum.

Eski plc_modbus_test.py ile ayni cikis dizilimi: kirmizi, yesil, mavi ve heartbeat bobinleri
her dongude yeniden yazilir (PLC bekcisi surekli yazim bekler); cikista hepsi sifirlanir.
"""

import time
from typing import List, Union

from plc_driver.light_logic import Light, parse_light
from plc_driver.modbus_tcp import ModbusTcpClient
from rcl_interfaces.msg import FloatingPointRange, IntegerRange, ParameterDescriptor
import rclpy
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String

LIGHT_OFF = Light(False, False, False)
MAX_COIL_ADDRESS = 65535


class PlcNode(Node):
    """Isik ve buzzer komutlarini alir, PLC'ye sabit hizda yazar, baglanti kopunca yeniden dener.

    PLC'ye ulasilamamasi surusu etkilemez; dugum yalnizca uyari loglar ve tekrar dener.
    """

    def __init__(self) -> None:
        """Parametreleri okur, abonelikleri ve zamanlayiciyi kurar.

        Raises:
            ValueError: initial_light gecersizse.
        """
        super().__init__('plc_driver')
        host = self._declare('host', '192.168.1.20', 'PLC IP adresi')
        port = self._declare('port', 502, 'PLC Modbus TCP portu', 1, 65535)
        unit_id = self._declare('unit_id', 1, 'Modbus birim (slave) numarasi', 0, 255)
        # Bir yazim ag uzerinde bir milisaniye civarinda cevaplaniyor; yarim saniye sessizlik
        # kopukluk demektir ve donguyu daha fazla bekletmemek icin kisa tutulur.
        timeout_s = self._declare('timeout', 0.5, 'Baglanti ve cevap bekleme suresi [s]',
                                  0.05, 5.0)
        # Eski betik 0.1 s'de bir yaziyordu; PLC heartbeat bekcisi bu sikliga gore ayarli olabilir.
        rate_hz = self._declare('rate', 10.0, "Cikislari PLC'ye yazma sikligi [Hz]", 1.0, 50.0)
        self.reconnect_period_s = self._declare(
            'reconnect_period', 2.0, 'Baglanti yokken yeniden deneme araligi [s]', 0.5, 30.0)
        self.coils = {name: self._declare(f'coil_{name}', address, f'{name} bobin adresi',
                                          0, MAX_COIL_ADDRESS)
                      for name, address in (('red', 0), ('green', 1), ('blue', 2),
                                            ('buzzer', 3), ('heartbeat', 4))}
        # Eski betikte buzzer yazimi yorum satiriydi; PLC kendi sesini veriyor, bu yuzden kapali.
        self.buzzer_enabled = self._declare(
            'enable_buzzer', False, 'Buzzer bobinini yaz (eski betikte kapaliydi)')
        self.light = parse_light(self._declare(
            'initial_light', 'green', 'Acilista isik: red, green, blue, white, off, red+green'))
        self.buzzer = False
        self.client = ModbusTcpClient(host, port, unit_id, timeout_s)
        self.next_connect_s = 0.0
        self.create_subscription(String, 'plc/light', self.on_light, 10)
        self.create_subscription(Bool, 'plc/buzzer', self.on_buzzer, 10)
        self.create_timer(1.0 / rate_hz, self.on_timer)
        self.get_logger().info(f'PLC {host}:{port} (birim {unit_id}), {rate_hz:.0f} Hz')

    def _declare(self, name: str, default: Union[str, bool, int, float], description: str,
                 low: Union[int, float, None] = None,
                 high: Union[int, float, None] = None) -> Union[str, bool, int, float]:
        """Parametreyi aciklama ve (sayisalsa) aralikla tanimlar, degerini dondurur.

        Args:
            name: Parametre adi.
            default: Varsayilan deger; tipi parametrenin tipini belirler.
            description: ASCII Turkce aciklama.
            low: Alt sinir; sayisal parametrelerde zorunlu.
            high: Ust sinir; sayisal parametrelerde zorunlu.

        Returns:
            Parametrenin gecerli degeri.
        """
        descriptor = ParameterDescriptor(description=description)
        if isinstance(default, bool):
            pass
        elif isinstance(default, float):
            descriptor.floating_point_range = [
                FloatingPointRange(from_value=low, to_value=high, step=0.0)]
        elif isinstance(default, int):
            descriptor.integer_range = [IntegerRange(from_value=low, to_value=high, step=1)]
        return self.declare_parameter(name, default, descriptor).value

    def on_light(self, message: String) -> None:
        """Yeni isik komutunu kaydeder; gecersizse eskisini korur.

        Args:
            message: Isik adi (ornek green, red+green, off).
        """
        try:
            self.light = parse_light(message.data)
        except ValueError as error:
            self.get_logger().warning(f'isik komutu reddedildi: {error}')
            return
        self.get_logger().info(f'isik: {message.data.strip().lower()}')

    def on_buzzer(self, message: Bool) -> None:
        """Buzzer istegini kaydeder.

        Args:
            message: True ise buzzer'a izin verilir.
        """
        if message.data and not self.buzzer_enabled:
            self.get_logger().warning(
                'buzzer istendi ama enable_buzzer false; PLC buzzer bobini yazilmiyor',
                throttle_duration_sec=10.0)
        self.buzzer = message.data

    def on_timer(self) -> None:
        """Baglanti yoksa yeniden dener; varsa tum cikislari bir kez yazar."""
        if not self.client.is_connected and not self._try_connect():
            return
        try:
            self._write_outputs(self.light, self.buzzer, heartbeat=True)
        except OSError as error:
            self.get_logger().warning(f'PLC yazimi basarisiz, baglanti kapatildi: {error}')

    def _try_connect(self) -> bool:
        """Yeniden deneme araligi dolduysa PLC'ye baglanir.

        Returns:
            Baglanti kuruldu mu.
        """
        now_s = time.monotonic()
        if now_s < self.next_connect_s:
            return False
        self.next_connect_s = now_s + self.reconnect_period_s
        try:
            self.client.connect()
        except OSError as error:
            self.get_logger().warning(
                f"PLC'ye baglanilamadi ({self.client.host}:{self.client.port}): {error}",
                throttle_duration_sec=10.0)
            return False
        self.get_logger().info('PLC baglandi')
        return True

    def _write_outputs(self, light: Light, buzzer: bool, heartbeat: bool) -> None:
        """Renk, (izinliyse) buzzer ve heartbeat bobinlerini sirayla yazar.

        Args:
            light: Renk cikislari.
            buzzer: Buzzer durumu.
            heartbeat: Heartbeat durumu.

        Raises:
            OSError: Yazim basarisiz olursa.
        """
        writes = [('red', light.red), ('green', light.green), ('blue', light.blue)]
        if self.buzzer_enabled:
            writes.append(('buzzer', buzzer))
        writes.append(('heartbeat', heartbeat))
        for name, value in writes:
            self.client.write_coil(self.coils[name], value)

    def shut_down(self) -> None:
        """Cikislari sifirlar (isik sonuk, heartbeat dusuk) ve baglantiyi kapatir."""
        if self.client.is_connected:
            try:
                self._write_outputs(LIGHT_OFF, False, heartbeat=False)
            except OSError as error:
                self.get_logger().warning(f'cikislar sifirlanamadi: {error}')
        self.client.close()


def main(args: List[str] = None) -> None:
    """Dugumu baslatir ve kapanirken PLC cikislarini sifirlar.

    Args:
        args: Komut satiri argumanlari; None ise sys.argv.
    """
    rclpy.init(args=args)
    try:
        node = PlcNode()
    except (ParameterException, ValueError) as error:
        rclpy.logging.get_logger('plc_driver').fatal(str(error))
        rclpy.try_shutdown()
        raise SystemExit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shut_down()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
