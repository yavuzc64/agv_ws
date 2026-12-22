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

"""Robota bagli kolu okuyup imzali UDP paketleriyle udp_teleop'a gonderen dugum.

Eski laptop_gonderici.py'nin robotta calisan karsiligidir; paket bicimi udp_teleop.agvproto'dan
gelir, boylece iki taraf hicbir zaman ayrismaz. Kolun isik cubugu surus durumunu, haritalama
oturumunda (/mapping/state geldiyse) haritalama durumunu da gosterir. Kare/yuvarlak tuslari
/mapping/set_paused servisine duraklat/devam istegi gonderir; servis yalnizca call_async ile
cagrilir, boylece surus dongusu hicbir zaman beklemez.
"""

import math
import os
import socket
import time
from typing import List, Optional, Union

from evdev import ecodes
from gamepad_udp_sender.gamepad_device import (
    find_gamepad, Gamepad, has_unreadable_input_devices)
from gamepad_udp_sender.light_logic import (
    choose_color, Color, MAPPING_ACTIVE, MAPPING_PAUSED, MAPPING_STATES, MAPPING_UNKNOWN,
    Palette)
from gamepad_udp_sender.sender_logic import (
    Command, Mapping, next_sequence, SenderState, STOP)
from rcl_interfaces.msg import FloatingPointRange, IntegerRange, ParameterDescriptor
import rclpy
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool
from udp_teleop import agvproto

STOP_BURST_COUNT = 10
STOP_BURST_INTERVAL_S = 0.01
MAPPING_STATE_TOPIC = '/mapping/state'
MAPPING_SERVICE = '/mapping/set_paused'
FAILURE_RUMBLE_FACTOR = 3


def parse_color(name: str, values: List[int]) -> Color:
    """Parametredeki renk listesini dogrular.

    Args:
        name: Hata mesaji icin parametre adi.
        values: Kirmizi, yesil, mavi.

    Returns:
        Renk.

    Raises:
        ValueError: Uc deger yoksa ya da 0..255 disindaysa.
    """
    if len(values) != 3 or any(not 0 <= value <= 255 for value in values):
        raise ValueError(f'{name}: 0..255 araliginda uc deger olmali')
    return (int(values[0]), int(values[1]), int(values[2]))


def parse_code(name: str, code_name: str) -> int:
    """Evdev kod adini (ornek BTN_TR) sayiya cevirir.

    Args:
        name: Hata mesaji icin parametre adi.
        code_name: evdev kod adi.

    Returns:
        Kod numarasi.

    Raises:
        ValueError: Ad bilinmiyorsa.
    """
    if code_name not in ecodes.ecodes:
        raise ValueError(f'{name}: bilinmeyen evdev kodu {code_name!r}')
    return ecodes.ecodes[code_name]


class GamepadSenderNode(Node):
    """Kolu sabit hizda okur ve her dongude bir paket gonderir.

    Kol yoksa, koptuysa, sessiz kaldiysa veya surus kapaliysa durdurma paketi gonderilir.
    Dugum tamamen olurse udp_teleop zaman asimiyla (0.25 s) zaten durur.
    """

    def __init__(self) -> None:
        """Parametreleri okur, anahtari yukler ve UDP soketini acar.

        Raises:
            ValueError: Kod adi veya renk gecersizse.
            SystemExit: Anahtar dosyasi cok kisaysa.
            OSError: Anahtar dosyasi okunamazsa.
        """
        super().__init__('gamepad_udp_sender')
        host = self._declare('target_host', '127.0.0.1', 'udp_teleop adresi')
        port = self._declare('target_port', agvproto.DEFAULT_PORT, 'udp_teleop UDP portu',
                             1, 65535)
        key_path = self._declare('key_path', agvproto.KEY_PATH, 'Ortak HMAC anahtar dosyasi')
        rate_hz = self._declare('rate', 50.0, 'Paket gonderim sikligi [Hz]', 5.0, 200.0)
        self.device_name = self._declare(
            'device_name', 'Wireless Controller', 'Kolun cekirdekteki tam adi')
        self.reconnect_period_s = self._declare(
            'reconnect_period', 0.5, 'Kol yokken yeniden arama araligi [s]', 0.1, 10.0)
        # Hareket sensoru dururken de en fazla 8 ms arayla veri gonderiyor; 0.2 s sessizlik
        # bu yuzden kesin kopma demektir, cekirdegin Bluetooth zaman asimini beklemeye gerek yok.
        self.link_timeout_s = self._declare(
            'link_timeout', 0.2, 'Bu kadar sure olay gelmezse kol kopmus sayilir [s]', 0.05, 1.0)
        self.hold_on_link_loss = bool(self._declare(
            'hold_on_link_loss', 0,
            'Kol kopunca acik surus kapanmasin (1); kol donunce cubuk notrken devam eder', 0, 1))
        self.rumble_ms = self._declare(
            'rumble_ms', 150, 'Surus acilip kapaninca titresim suresi; 0 kapali [ms]', 0, 1000)
        self.colors = {
            status: parse_color(name, self._declare(name, default, description))
            for status, name, default, description in (
                ('disabled', 'color_disabled', [255, 0, 0], 'Surus kapaliyken renk (RGB)'),
                ('enabled', 'color_enabled', [0, 255, 0], 'Surus acikken renk (RGB)'),
                ('boost', 'color_boost', [160, 0, 255], 'Turbo basiliyken renk (RGB)'),
                ('exit', 'color_exit', [0, 0, 64], 'Dugum kapaninca renk (RGB)'),
                ('mapping', 'color_mapping', [0, 255, 180], 'Haritaliyorken renk (RGB)'),
                ('paused', 'color_paused', [255, 110, 0], 'Haritalama duraklatilinca renk (RGB)'),
                ('unknown', 'color_unknown', [255, 0, 200],
                 'Haritalama durumu bilinmiyorken renk (RGB)'))}
        self.palette = self._declare_palette()
        self.light_period_s = 1.0 / self._declare(
            'light_rate', 20.0, 'Isik cubugu en fazla bu siklikta yazilir [Hz]', 1.0, 50.0)
        self.mapping_state_timeout_s = self._declare(
            'mapping_state_timeout', 1.5,
            'Bu kadar sure /mapping/state gelmezse durum bilinmiyor sayilir [s]', 0.5, 10.0)
        self.mapping_request_timeout_s = self._declare(
            'mapping_request_timeout', 2.0, 'Duraklat/devam isteginin cevap suresi [s]',
            0.2, 10.0)
        mapping = Mapping(**{
            field: parse_code(field, self._declare(field, default, description))
            for field, default, description in (
                ('enable_button', 'BTN_TR', 'Surusu acip kapatan tus (R1)'),
                ('stop_button', 'BTN_START', 'Surusu kapatan tus (Options)'),
                ('throttle_axis', 'ABS_Y', 'Ileri/geri ekseni (sol cubuk Y)'),
                ('turn_axis', 'ABS_RX', 'Donus ekseni (sag cubuk X)'),
                ('boost_axis', 'ABS_Z', 'Turbo tetigi ekseni (L2)'),
                ('mapping_pause_button', 'BTN_WEST', 'Haritalamayi duraklatan tus (kare)'),
                ('mapping_resume_button', 'BTN_EAST', 'Haritalamayi surduren tus (yuvarlak)'))})
        self.state = SenderState(
            mapping,
            deadzone=self._declare('deadzone', 0.12, 'Cubuk olu bolgesi (oran)', 0.0, 0.5),
            boost_threshold=self._declare(
                'boost_threshold', 0.5, 'Turbonun acildigi tetik orani', 0.05, 0.95),
            hold_on_link_loss=self.hold_on_link_loss)

        self.key = agvproto.load_key(os.path.expanduser(key_path))
        self.target = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sequence = 0
        self.gamepad: Optional[Gamepad] = None
        self.next_search_s = 0.0
        self.status = ''
        self.was_enabled = False
        self.mapping_state: Optional[str] = None
        self.mapping_state_s = 0.0
        self.pending_request = None
        self.pending_target: Optional[str] = None
        self.pending_deadline_s = 0.0
        # Transient local: kol dugumu kopruden sonra acilsa da son durumu hemen alir.
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, MAPPING_STATE_TOPIC, self.on_mapping_state, state_qos)
        self.mapping_client = self.create_client(SetBool, MAPPING_SERVICE)
        self.create_timer(1.0 / rate_hz, self.on_timer)
        self.get_logger().info(
            f'gonderiliyor: UDP {host}:{port}, {rate_hz:.0f} Hz; kol: {self.device_name!r}')

    def _declare(self, name: str, default: Union[str, int, float, List[int]], description: str,
                 low: Union[int, float, None] = None,
                 high: Union[int, float, None] = None) -> Union[str, int, float, List[int]]:
        """Parametreyi aciklama ve (sayisalsa) aralikla tanimlar, degerini dondurur.

        Args:
            name: Parametre adi.
            default: Varsayilan deger; tipi parametrenin tipini belirler.
            description: ASCII Turkce aciklama.
            low: Alt sinir; tek sayisal parametrelerde zorunlu.
            high: Ust sinir; tek sayisal parametrelerde zorunlu.

        Returns:
            Parametrenin gecerli degeri.
        """
        descriptor = ParameterDescriptor(description=description)
        if isinstance(default, float):
            descriptor.floating_point_range = [
                FloatingPointRange(from_value=low, to_value=high, step=0.0)]
        elif isinstance(default, int):
            descriptor.integer_range = [IntegerRange(from_value=low, to_value=high, step=1)]
        value = self.declare_parameter(name, default, descriptor).value
        return list(value) if isinstance(default, list) else value

    def _declare_palette(self) -> Palette:
        """Animasyon parametrelerini okuyup renklerle birlikte paleti kurar.

        Returns:
            Isik paleti.
        """
        return Palette(
            disabled=self.colors['disabled'], enabled=self.colors['enabled'],
            boost=self.colors['boost'], mapping=self.colors['mapping'],
            paused=self.colors['paused'], unknown=self.colors['unknown'],
            breath_period_s=self._declare(
                'breath_period', 2.0, 'Haritaliyorken nefes periyodu [s]', 0.5, 10.0),
            breath_min=self._declare(
                'breath_min', 0.2, 'Nefesin en dusuk parlaklik orani', 0.0, 1.0),
            blink_hz=self._declare(
                'blink_rate', 4.0, 'Durum bilinmiyorken yanip sonme sikligi [Hz]', 0.5, 10.0),
            pending_blink_hz=self._declare(
                'pending_blink_rate', 8.0, 'Cevap beklenirken yanip sonme sikligi [Hz]',
                0.5, 10.0))

    def on_mapping_state(self, message: String) -> None:
        """Haritalama durumunu saklar; ilk mesaj haritalama isik profilini acar.

        Args:
            message: mapping, paused veya unknown.
        """
        state = message.data if message.data in MAPPING_STATES else MAPPING_UNKNOWN
        if self.mapping_state is None:
            self.get_logger().info('haritalama oturumu bulundu: isik haritalama profilinde')
        self.mapping_state = state
        self.mapping_state_s = time.monotonic()

    def current_mapping_state(self, now_s: float) -> Optional[str]:
        """Gecerli haritalama durumunu verir; mesaj eskidiyse bilinmiyor sayar.

        Args:
            now_s: Su anki zaman (monotonic) [s].

        Returns:
            Durum; haritalama oturumu hic gorulmediyse None.
        """
        if self.mapping_state is None:
            return None
        if now_s - self.mapping_state_s > self.mapping_state_timeout_s:
            return MAPPING_UNKNOWN
        return self.mapping_state

    def on_timer(self) -> None:
        """Kolu okur ve tek paket gonderir; kol yoksa durdurma paketi gonderir."""
        now_s = time.monotonic()
        if self.gamepad is None:
            self._try_connect(now_s)
        command = (self._read_command(now_s) if self.gamepad is not None
                   else self.state.idle_command())
        self.send(command)
        if self.gamepad is not None:
            self._handle_mapping_request(self.state.mapping_request(self.gamepad.buttons), now_s)
        self._check_pending_request(now_s)
        self._show_state(command, now_s)

    def _handle_mapping_request(self, pause: Optional[bool], now_s: float) -> None:
        """Kare/yuvarlak basisini kopru servisine bloklamadan iletir.

        Args:
            pause: True duraklat, False devam, None istek yok.
            now_s: Su anki zaman (monotonic) [s].
        """
        if pause is None:
            return
        if self.mapping_state is None:
            self.get_logger().warning('haritalama oturumu yok, tus yok sayildi',
                                      throttle_duration_sec=5.0)
            return
        if self.pending_request is not None:
            self.get_logger().info('onceki istek suruyor, tus yok sayildi')
            return
        if not self.mapping_client.service_is_ready():
            self._report_mapping_failure(f'{MAPPING_SERVICE} servisi yok')
            return
        self.pending_request = self.mapping_client.call_async(SetBool.Request(data=pause))
        self.pending_target = MAPPING_PAUSED if pause else MAPPING_ACTIVE
        self.pending_deadline_s = now_s + self.mapping_request_timeout_s
        self.get_logger().info('haritalama ' + ('duraklat' if pause else 'devam') + ' istendi')

    def _check_pending_request(self, now_s: float) -> None:
        """Bekleyen istegin cevabina veya zaman asimina bakar.

        Args:
            now_s: Su anki zaman (monotonic) [s].
        """
        if self.pending_request is None:
            return
        if self.pending_request.done():
            response = self.pending_request.result()
            self._clear_pending_request()
            if response is not None and response.success:
                self.get_logger().info(f'haritalama: {response.message}')
                self._rumble(self.rumble_ms)
            else:
                message = response.message if response is not None else 'cevap yok'
                self._report_mapping_failure(message)
        elif now_s > self.pending_deadline_s:
            self.mapping_client.remove_pending_request(self.pending_request)
            self._clear_pending_request()
            self._report_mapping_failure(
                f'{self.mapping_request_timeout_s:.1f} s icinde cevap gelmedi')

    def _clear_pending_request(self) -> None:
        """Bekleyen istegi unutur."""
        self.pending_request = None
        self.pending_target = None

    def _report_mapping_failure(self, reason: str) -> None:
        """Basarisiz istegi loglar ve uzun titresimle bildirir.

        Args:
            reason: Log satiri.
        """
        self.get_logger().warning(f'haritalama istegi basarisiz: {reason}')
        self._rumble(self.rumble_ms * FAILURE_RUMBLE_FACTOR)

    def _try_connect(self, now_s: float) -> None:
        """Kolu arar ve bulursa surus KAPALI olarak acar.

        Args:
            now_s: Su anki zaman (monotonic) [s].
        """
        if now_s < self.next_search_s:
            return
        self.next_search_s = now_s + self.reconnect_period_s
        try:
            paths = find_gamepad(self.device_name)
            if paths is None:
                self._warn_if_input_unreadable()
                return
            gamepad = Gamepad(paths, now_s)
        except OSError as error:
            self.get_logger().warning(f'kol acilamadi: {error}', throttle_duration_sec=5.0)
            return
        self.gamepad = gamepad
        self.state.on_connect(gamepad.buttons)
        self.get_logger().info(
            f'kol baglandi: {paths.pad}, hareket sensoru {paths.motion}, LED {paths.led_dir}')
        if not gamepad.has_heartbeat():
            self.get_logger().warning(
                'hareket sensoru bulunamadi: kopma yalnizca tus/cubuk olaylarindan anlasilir')

    def _warn_if_input_unreadable(self) -> None:
        """Giris aygitlari okunamiyorsa sebebini ve cozumunu loglar."""
        if has_unreadable_input_devices():
            self.get_logger().warning(
                'giris aygitlari okunamiyor: bu oturum input grubunda degil. Oturumu kapatip '
                'acin veya komutu sg input -c "..." ile calistirin',
                throttle_duration_sec=10.0)

    def _read_command(self, now_s: float) -> Command:
        """Kolun yeni olaylarini okuyup komut uretir; kopma veya sessizlikte surusu kapatir.

        Args:
            now_s: Su anki zaman (monotonic) [s].

        Returns:
            Gonderilecek komut.
        """
        try:
            self.gamepad.poll(now_s)
        except OSError as error:
            self._drop_gamepad(f'kol koptu: {error}')
            return self.state.idle_command()
        if self.gamepad.is_silent(now_s, self.link_timeout_s):
            self._drop_gamepad(f'koldan {self.link_timeout_s:.2f} s veri gelmedi')
            return self.state.idle_command()
        return self.state.update(self.gamepad.buttons, self.gamepad.axes)

    def _drop_gamepad(self, reason: str) -> None:
        """Kolu birakir ve surusu kapatir; kol tekrar bulunursa KAPALI baslar.

        Args:
            reason: Log satiri.
        """
        self.gamepad.close()
        self.gamepad = None
        self.state.on_disconnect()
        outcome = 'surus beklemede (kol donunce cubuk notrken devam)' if self.state.is_held \
            else 'surus kapatildi'
        self.get_logger().warning(f'{reason}, {outcome}')

    def _show_state(self, command: Command, now_s: float) -> None:
        """Durumu log, isik cubugu ve titresimle gosterir.

        Args:
            command: Bu dongude gonderilen komut.
            now_s: Su anki zaman (monotonic) [s].
        """
        mapping_state = self.current_mapping_state(now_s)
        if self.gamepad is None:
            status = 'KOL YOK - durdurma paketi gonderiliyor'
        elif not command.enable:
            status = 'SURUS KAPALI (R1 ile ac)'
        elif command.boost:
            status = 'SURUS ACIK, TURBO'
        else:
            status = 'SURUS ACIK'
        if mapping_state is not None:
            status += f'; haritalama: {mapping_state}'
        if status != self.status:
            self.get_logger().info(status)
            self.status = status
        if self.gamepad is None:
            self.was_enabled = False
            return
        # Animasyon zamani light_rate adimina yuvarlanir; set_color ayni rengi tekrar yazmadigi
        # icin Bluetooth'a giden isik raporu en fazla light_rate siklikta olur.
        light_s = math.floor(now_s / self.light_period_s) * self.light_period_s
        color = choose_color(command.enable, command.boost, mapping_state, self.pending_target,
                             light_s, self.palette)
        self._set_color(color)
        if command.enable != self.was_enabled:
            self._rumble(self.rumble_ms)
        self.was_enabled = command.enable

    def _set_color(self, color: Color) -> None:
        """Isik cubugunu boyar; yazilamazsa yalnizca uyarir.

        Args:
            color: Kirmizi, yesil, mavi.
        """
        # Isik ve titresim yalnizca bilgi verir; biri yazilamazsa digeri ve surus etkilenmez.
        try:
            self.gamepad.set_color(color)
        except OSError as error:
            self.get_logger().warning(f'isik yazilamadi (udev kurali yuklu mu?): {error}',
                                      throttle_duration_sec=30.0)

    def _rumble(self, duration_ms: int) -> None:
        """Kol bagliysa titretir; gonderilemezse yalnizca uyarir.

        Args:
            duration_ms: Titresim suresi [ms].
        """
        if self.gamepad is None:
            return
        try:
            self.gamepad.rumble(duration_ms)
        except OSError as error:
            self.get_logger().warning(f'titresim gonderilemedi: {error}',
                                      throttle_duration_sec=30.0)

    def send(self, command: Command) -> None:
        """Komutu imzalayip gonderir.

        Args:
            command: Gonderilecek komut.
        """
        self.sequence = next_sequence(self.sequence, int(time.time() * 1000))
        packet = agvproto.pack(self.key, self.sequence, command.enable, command.throttle,
                               command.turn, command.boost)
        try:
            self.sock.sendto(packet, self.target)
        except OSError:
            # Ag arayuzu gecici olarak yoksa dugum cokmez; alici zaman asimiyla zaten durur.
            pass

    def shut_down(self) -> None:
        """Durdurma paketleri gonderir, isik cubugunu cikis rengine alir, kaynaklari kapatir."""
        for _ in range(STOP_BURST_COUNT):
            self.send(STOP)
            time.sleep(STOP_BURST_INTERVAL_S)
        if self.gamepad is not None:
            try:
                self.gamepad.set_color(self.colors['exit'])
            except OSError:
                pass
            self.gamepad.close()
            self.gamepad = None
        self.sock.close()


def main(args: Optional[list] = None) -> None:
    """Dugumu calistirir; cikista durdurma paketleri gonderir.

    Args:
        args: rclpy komut satiri argumanlari.
    """
    rclpy.init(args=args)
    try:
        node = GamepadSenderNode()
    except (OSError, ParameterException, SystemExit, ValueError) as error:
        rclpy.logging.get_logger('gamepad_udp_sender').fatal(str(error))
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
