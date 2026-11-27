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

"""PLC'nin isik, buzzer, heartbeat cikislarini ve Hokuyo alan modunu ROS konularindan suren dugum.

Eski plc_modbus_test.py ile ayni cikis dizilimi: kirmizi, yesil, mavi ve heartbeat bobinleri
her dongude yeniden yazilir (PLC bekcisi surekli yazim bekler); cikista hepsi sifirlanir.
Hokuyo alan modu holding register'a (varsayilan 0) yazilir: yalniz degisince yazilir, geri okunur
ve onaylanmis mod plc/field_mode_state konusuna yayinlanir. Pivot modu (PLC guvenlik alani kapali)
yenilenmezse kendiliginden normal moda doner.
"""

import time
from typing import List, Union

from plc_driver.light_logic import BuzzerPulse, Light, parse_light
from plc_driver.modbus_tcp import ModbusError, ModbusTcpClient
from rcl_interfaces.msg import FloatingPointRange, IntegerRange, ParameterDescriptor
import rclpy
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

LIGHT_OFF = Light(False, False, False)
MAX_COIL_ADDRESS = 65535
MAX_REGISTER_VALUE = 65535
FIELD_MODES = ('pivot', 'normal', 'wide')
SAFE_FIELD_MODE = 'normal'
FAULT_PREFIX = 'fault:'
SWITCHING_STATE = 'switching'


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
        # Kesintisiz otmez (kullanici, 2026-11-25): istek surdukce calar, susar, yine calar.
        self.buzzer_pulse = BuzzerPulse(
            self._declare('buzzer_on_time', 3.0, 'Buzzer calma suresi [s]', 0.1, 10.0),
            self._declare('buzzer_off_time', 7.0, 'Calmadan sonraki susma [s]', 1.0, 600.0))
        self.light = parse_light(self._declare(
            'initial_light', 'green', 'Acilista isik: red, green, blue, white, off, red+green'))
        self.buzzer = False
        self.client = ModbusTcpClient(host, port, unit_id, timeout_s)
        self.next_connect_s = 0.0
        self._init_field_mode()
        self.create_subscription(String, 'plc/light', self.on_light, 10)
        self.create_subscription(Bool, 'plc/buzzer', self.on_buzzer, 10)
        self.create_subscription(String, 'plc/field_mode', self.on_field_mode, 10)
        self.field_state_pub = self.create_publisher(
            String, 'plc/field_mode_state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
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
            light = parse_light(message.data)
        except ValueError as error:
            self.get_logger().warning(f'isik komutu reddedildi: {error}')
            return
        # agv_manager komutu aralikla yineler: yalniz degisiklik yazilir.
        if light != self.light:
            self.get_logger().info(f'isik: {message.data.strip().lower()}')
        self.light = light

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
        """Baglanti yoksa yeniden dener; varsa tum cikislari yazar ve alan modunu esler."""
        self._watch_pivot_refresh()
        if not self.client.is_connected and not self._try_connect():
            self._set_field_state(f'{FAULT_PREFIX}PLC baglantisi yok')
            return
        try:
            buzzer = self.buzzer_pulse.sample(self.buzzer, time.monotonic())
            self._write_outputs(self.light, buzzer, heartbeat=True)
        except OSError as error:
            self.get_logger().warning(f'PLC yazimi basarisiz, baglanti kapatildi: {error}')
            return
        self._sync_field_mode()

    def _init_field_mode(self) -> None:
        """Alan modu parametrelerini ve durumunu hazirlar."""
        self.field_register = self._declare(
            'field_mode_register', 0, 'Hokuyo alan modu holding register adresi',
            0, MAX_COIL_ADDRESS)
        # Sahada lidar alaniyla dogrulandi (kullanici, 2026-11-25): 0 yavas, 1 genis, 2 pivot.
        self.field_values = {
            mode: self._declare(f'field_mode_value_{mode}', value,
                                f'{mode} modu icin register degeri', 0, MAX_REGISTER_VALUE)
            for mode, value in (('pivot', 2), ('normal', 0), ('wide', 1))}
        self.field_readback = self._declare(
            'field_mode_readback', True, 'Yazilan modu 03 ile geri oku ve dogrula')
        # Hokuyo alan degisimi 1 s suruyor (kullanici); onay bu sure dolunca verilir.
        self.field_switch_s = self._declare(
            'field_mode_switch_time', 1.0, 'Hokuyo alan gecisinin suresi [s]', 0.0, 30.0)
        # Pivot modunda PLC guvenlik alani kapali; PLC'nin kendi zaman asimi bilinmiyor, bu yuzden
        # yenilenmeyen pivot istegi yazilim tarafinda kisa surede normale doner.
        self.pivot_timeout_s = self._declare(
            'field_mode_pivot_timeout', 5.0, 'Yenilenmeyen pivot isteginin suresi [s]', 0.5, 600.0)
        self.field_requested = SAFE_FIELD_MODE
        self.field_written: Union[str, None] = None
        self.field_written_at_s = 0.0
        self.field_state = ''
        self.last_pivot_request_s = 0.0

    def on_field_mode(self, message: String) -> None:
        """Istenen alan modunu kaydeder; gecersizse eskisini korur.

        Args:
            message: pivot, normal ya da wide.
        """
        mode = message.data.strip().lower()
        if mode not in FIELD_MODES:
            self.get_logger().warning(f'alan modu reddedildi: {message.data!r}')
            return
        if mode == 'pivot':
            self.last_pivot_request_s = time.monotonic()
        if mode != self.field_requested:
            self.get_logger().info(f'alan modu istegi: {mode}')
        self.field_requested = mode

    def _watch_pivot_refresh(self) -> None:
        """Yenilenmeyen pivot istegini normal moda dondurur."""
        if (self.field_requested == 'pivot'
                and time.monotonic() - self.last_pivot_request_s > self.pivot_timeout_s):
            self.get_logger().warning('pivot istegi yenilenmedi, normal moda donuluyor')
            self.field_requested = SAFE_FIELD_MODE

    def _sync_field_mode(self) -> None:
        """Istenen modu yazar; gecis suresi dolunca geri okuyup onayli durumu yayinlar."""
        requested = self.field_requested
        try:
            if self.field_written != requested:
                self.client.write_register(self.field_register, self.field_values[requested])
                self.field_written, self.field_written_at_s = requested, time.monotonic()
                self._set_field_state(SWITCHING_STATE)
            if time.monotonic() - self.field_written_at_s < self.field_switch_s:
                return
            if self.field_readback:
                actual = self.client.read_holding_register(self.field_register)
                expected = self.field_values[self.field_written]
                if actual != expected:
                    self._set_field_state(
                        f'{FAULT_PREFIX}geri okuma uymuyor ({actual} != {expected})')
                    return
        except (OSError, ModbusError) as error:
            self.field_written = None
            self._set_field_state(f'{FAULT_PREFIX}{error}')
            return
        self._set_field_state(self.field_written)

    def _set_field_state(self, state: str) -> None:
        """Onayli alan durumunu degisince yayinlar.

        Args:
            state: Mod adi ya da fault:<neden>.
        """
        if state == self.field_state:
            return
        self.field_state = state
        self.field_state_pub.publish(String(data=state))
        if state.startswith(FAULT_PREFIX):
            self.get_logger().warning(f'alan modu: {state}')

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
                self.client.write_register(self.field_register, self.field_values[SAFE_FIELD_MODE])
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
