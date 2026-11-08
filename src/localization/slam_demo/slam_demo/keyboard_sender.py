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

"""Laptoptan klavyeyle surus ve haritalama duraklat/devam: pygame penceresi + imzali UDP.

GECICI DEMO: kol kullanilamazken; asil haritalama paketi gelince silinir (K16). Robot tarafinda
udp_teleop kolsuz acilmis olmali (ros2 launch slam_demo ekf_mapping.launch.py gamepad:=false).
Laptopta ROS_DOMAIN_ID=42, ROS_STATIC_PEERS=<robot IP> ve ~/.agv_key (robottakiyle ayni) gerekir.

    ros2 run slam_demo keyboard_sender --host <robot IP> [--max-stick 0.6]

Tuslar: W/S veya yukari/asagi gaz, A/D veya sol/sag donus, Enter surusu ac/kapat, Bosluk veya Esc
surusu kapat, P haritalamayi duraklat, R devam et, Q cikis. Tus birakilinca robot durur; pencere
odagini kaybederse surus kapanir.
"""

import argparse
import os
import socket
import sys
import time
from typing import List, Optional

from ament_index_python.packages import get_package_share_directory
from gamepad_udp_sender.light_logic import (
    choose_color, Color, MAPPING_ACTIVE, MAPPING_PAUSED, MAPPING_UNKNOWN, Palette)
from gamepad_udp_sender.sender_logic import Command, next_sequence, STOP
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_demo.keyboard_logic import Keys, KeyboardState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from udp_teleop import agvproto
import yaml

MAPPING_STATE_TOPIC = '/mapping/state'
MAPPING_SERVICE = '/mapping/set_paused'
STATE_TIMEOUT_S = 1.5
REQUEST_TIMEOUT_S = 2.0
STOP_BURST_COUNT = 10
STOP_BURST_INTERVAL_S = 0.01
NOTICE_DURATION_S = 3.0
WINDOW_SIZE = (560, 300)
BAND_HEIGHT = 90
BACKGROUND = (24, 24, 28)
TEXT_COLOR = (230, 230, 230)
GAMEPAD_PARAMETERS = 'gamepad_udp_sender.yaml'


def load_palette() -> Palette:
    """Isik renklerini kolun ayar dosyasindan okur; pencere seridi kolla ayni renkte olur.

    Returns:
        Kol profiliyle ayni renk ve animasyon ayarlari.
    """
    path = os.path.join(get_package_share_directory('bringup'), 'config', GAMEPAD_PARAMETERS)
    with open(path) as file:
        values = yaml.safe_load(file)['gamepad_udp_sender']['ros__parameters']
    return Palette(
        disabled=tuple(values['color_disabled']), enabled=tuple(values['color_enabled']),
        boost=tuple(values['color_boost']), mapping=tuple(values['color_mapping']),
        paused=tuple(values['color_paused']), unknown=tuple(values['color_unknown']),
        breath_period_s=values['breath_period'], breath_min=values['breath_min'],
        blink_hz=values['blink_rate'], pending_blink_hz=values['pending_blink_rate'])


class MappingLink:
    """Haritalama durumunu dinler ve duraklat/devam istegini bloklamadan iletir.

    Attributes:
        pending_target: Cevabi beklenen istegin hedef durumu; yoksa None.
    """

    def __init__(self, node: Node) -> None:
        """Abonelik ve servis istemcisini kurar.

        Args:
            node: Kullanilacak ROS dugumu.
        """
        self.node = node
        self.state: Optional[str] = None
        self.state_s = 0.0
        self.pending = None
        self.pending_target: Optional[str] = None
        self.deadline_s = 0.0
        # Kopru durumu transient_local yayinlar; gec baslayan pencere son degeri hemen alir.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, MAPPING_STATE_TOPIC, self._on_state, qos)
        self.client = node.create_client(SetBool, MAPPING_SERVICE)

    def _on_state(self, message: String) -> None:
        """Gelen durumu saklar.

        Args:
            message: mapping, paused veya unknown.
        """
        self.state = message.data
        self.state_s = time.monotonic()

    def current_state(self, now_s: float) -> Optional[str]:
        """Haritalama durumunu verir; kopru susmussa bilinmiyor sayar.

        Args:
            now_s: Su anki zaman (monotonic) [s].

        Returns:
            Durum; hic mesaj gelmediyse None (haritalama oturumu yok).
        """
        if self.state is None:
            return None
        return self.state if now_s - self.state_s <= STATE_TIMEOUT_S else MAPPING_UNKNOWN

    def request(self, pause: bool, now_s: float) -> str:
        """Duraklat veya devam istegini gonderir.

        Args:
            pause: True duraklat, False devam.
            now_s: Su anki zaman (monotonic) [s].

        Returns:
            Pencerede gosterilecek kisa not.
        """
        if self.state is None:
            return 'haritalama oturumu yok (/mapping/state gelmedi)'
        if self.pending is not None:
            return 'onceki istek suruyor'
        if not self.client.service_is_ready():
            return f'{MAPPING_SERVICE} servisi yok'
        self.pending = self.client.call_async(SetBool.Request(data=pause))
        self.pending_target = MAPPING_PAUSED if pause else MAPPING_ACTIVE
        self.deadline_s = now_s + REQUEST_TIMEOUT_S
        return 'duraklat istendi' if pause else 'devam istendi'

    def poll(self, now_s: float) -> Optional[str]:
        """Bekleyen istegin cevabina veya zaman asimina bakar.

        Args:
            now_s: Su anki zaman (monotonic) [s].

        Returns:
            Istek bittiyse pencerede gosterilecek not, suruyorsa None.
        """
        if self.pending is None:
            return None
        if self.pending.done():
            response = self.pending.result()
            self.pending = None
            self.pending_target = None
            if response is not None and response.success:
                return f'haritalama: {response.message}'
            return 'istek basarisiz: ' + (response.message if response is not None else 'cevap yok')
        if now_s <= self.deadline_s:
            return None
        self.client.remove_pending_request(self.pending)
        self.pending = None
        self.pending_target = None
        return f'istek basarisiz: {REQUEST_TIMEOUT_S:.0f} s icinde cevap gelmedi'


class Sender:
    """Komutu imzalayip udp_teleop'a gonderir."""

    def __init__(self, host: str, port: int, key_path: str) -> None:
        """Anahtari yukler ve UDP soketini acar.

        Args:
            host: Robotun adresi.
            port: udp_teleop UDP portu.
            key_path: Ortak HMAC anahtar dosyasi.

        Raises:
            SystemExit: Anahtar dosyasi cok kisaysa.
            OSError: Anahtar dosyasi okunamazsa.
        """
        self.key = agvproto.load_key(os.path.expanduser(key_path))
        self.target = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sequence = 0

    def send(self, command: Command) -> None:
        """Komutu tek paket olarak gonderir.

        Args:
            command: Gonderilecek komut.
        """
        self.sequence = next_sequence(self.sequence, int(time.time() * 1000))
        packet = agvproto.pack(self.key, self.sequence, command.enable, command.throttle,
                               command.turn, command.boost)
        try:
            self.sock.sendto(packet, self.target)
        except OSError:
            # Ag gecici yoksa pencere cokmez; alici 0.25 s sonra zaten durur.
            pass

    def stop(self) -> None:
        """Durdurma paketleri gonderir ve soketi kapatir."""
        for _ in range(STOP_BURST_COUNT):
            self.send(STOP)
            time.sleep(STOP_BURST_INTERVAL_S)
        self.sock.close()


def read_keys(pygame) -> Keys:
    """Klavyenin o anki durumunu okur.

    Args:
        pygame: Yuklenmis pygame modulu.

    Returns:
        Tus durumlari; odak pencerede degilse focused False.
    """
    pressed = pygame.key.get_pressed()

    def held(*codes: int) -> bool:
        return any(pressed[code] for code in codes)

    return Keys(
        forward=held(pygame.K_w, pygame.K_UP), backward=held(pygame.K_s, pygame.K_DOWN),
        left=held(pygame.K_a, pygame.K_LEFT), right=held(pygame.K_d, pygame.K_RIGHT),
        enable=held(pygame.K_RETURN, pygame.K_KP_ENTER),
        disable=held(pygame.K_SPACE, pygame.K_ESCAPE),
        pause=held(pygame.K_p), resume=held(pygame.K_r),
        focused=bool(pygame.key.get_focused()))


def status_lines(command: Command, mapping_state: Optional[str], notice: str) -> List[str]:
    """Pencerede gosterilecek metin satirlarini hazirlar.

    Args:
        command: Bu dongude gonderilen komut.
        mapping_state: Haritalama durumu; None ise oturum yok.
        notice: Son istek notu; bos olabilir.

    Returns:
        Ust uste yazilacak satirlar.
    """
    drive = 'SURUS ACIK' if command.enable else 'SURUS KAPALI (Enter ile ac)'
    mapping = 'yok (/mapping/state gelmedi)' if mapping_state is None else mapping_state
    return [drive, f'gaz {command.throttle:5d}   donus {command.turn:5d}',
            f'haritalama: {mapping}', notice, '',
            'W/S gaz  A/D donus  Enter ac/kapat  Bosluk/Esc kapat',
            'P duraklat  R devam  Q cikis']


def draw(pygame, screen, font, band_color: Color, lines: List[str]) -> None:
    """Pencereyi renk seridi ve metinle cizer.

    Args:
        pygame: Yuklenmis pygame modulu.
        screen: Cizim yuzeyi.
        font: Metin yazi tipi.
        band_color: Ust seridin rengi (kolun isik rengiyle ayni profil).
        lines: Yazilacak satirlar.
    """
    screen.fill(BACKGROUND)
    pygame.draw.rect(screen, band_color, (0, 0, WINDOW_SIZE[0], BAND_HEIGHT))
    for index, line in enumerate(lines):
        screen.blit(font.render(line, True, TEXT_COLOR),
                    (16, BAND_HEIGHT + 12 + index * 24))
    pygame.display.flip()


def parse_arguments(argv: Optional[List[str]]) -> argparse.Namespace:
    """Komut satirini okur.

    Args:
        argv: Argumanlar; None ise sys.argv.

    Returns:
        Okunan argumanlar.
    """
    parser = argparse.ArgumentParser(description='Klavye ile surus ve haritalama duraklat/devam')
    parser.add_argument('--host', required=True, help='robotun IP adresi (udp_teleop)')
    parser.add_argument('--port', type=int, default=agvproto.DEFAULT_PORT, help='UDP portu')
    parser.add_argument('--key', default=agvproto.KEY_PATH, help='ortak HMAC anahtar dosyasi')
    parser.add_argument('--rate', type=float, default=50.0, help='paket sikligi [Hz]')
    # Degerler ekf_mapping'in 0.30 m/s ayariyla (iz 0.518 m) hesaplandi: gaz tam = 0.30 m/s,
    # yerinde donus 0.5 = 0.29 rad/s, giderken donus 1.0 = 0.29 rad/s (v 0.225 m/s).
    parser.add_argument('--max-stick', type=float, default=1.0,
                        help='ileri/geri tusunun cubuk orani, 0..1 (1.0 = azami hiz)')
    parser.add_argument('--turn-in-place', type=float, default=0.5,
                        help='gaz yokken donus tusunun cubuk orani, 0..1')
    parser.add_argument('--turn-moving', type=float, default=1.0,
                        help='gaz varken donus tusunun cubuk orani, 0..1')
    arguments = parser.parse_args(argv)
    limits = (arguments.max_stick, arguments.turn_in_place, arguments.turn_moving)
    if not all(0.0 < limit <= 1.0 for limit in limits) or arguments.rate < 5.0:
        parser.error('--max-stick, --turn-in-place, --turn-moving 0..1 ve --rate en az 5 olmali')
    return arguments


def run_loop(pygame, arguments: argparse.Namespace, sender: Sender, link: MappingLink,
             node: Node) -> None:
    """Pencere dongusunu calistirir: tus oku, komut uret, gonder, ciz.

    Args:
        pygame: Yuklenmis pygame modulu.
        arguments: Komut satiri argumanlari.
        sender: UDP gondericisi.
        link: Haritalama baglantisi.
        node: Servis ve abonelik geri cagrilari icin ROS dugumu.
    """
    palette = load_palette()
    screen = pygame.display.set_mode(WINDOW_SIZE)
    pygame.display.set_caption('AGV klavye (GECICI DEMO)')
    font = pygame.font.Font(None, 26)
    clock = pygame.time.Clock()
    state = KeyboardState(arguments.max_stick, arguments.turn_in_place, arguments.turn_moving)
    notice, notice_until_s = '', 0.0
    running = True
    while running:
        now_s = time.monotonic()
        for event in pygame.event.get():
            running = running and event.type != pygame.QUIT and not (
                event.type == pygame.KEYDOWN and event.key == pygame.K_q)
        rclpy.spin_once(node, timeout_sec=0.0)
        keys = read_keys(pygame)
        command = state.update(keys)
        sender.send(command)
        request = state.mapping_request(keys)
        if request is not None:
            notice, notice_until_s = link.request(request, now_s), now_s + NOTICE_DURATION_S
        finished = link.poll(now_s)
        if finished is not None:
            notice, notice_until_s = finished, now_s + NOTICE_DURATION_S
        mapping_state = link.current_state(now_s)
        color = choose_color(command.enable, False, mapping_state, link.pending_target, now_s,
                             palette)
        draw(pygame, screen, font, color,
             status_lines(command, mapping_state, notice if now_s < notice_until_s else ''))
        clock.tick(arguments.rate)


def main(args: Optional[List[str]] = None) -> None:
    """Pencereyi acar ve cikista durdurma paketleri gonderir.

    Args:
        args: Komut satiri argumanlari.
    """
    arguments = parse_arguments(args)
    try:
        import pygame
    except ImportError:
        sys.exit('pygame yok: sudo apt install python3-pygame')
    sender = Sender(arguments.host, arguments.port, arguments.key)
    rclpy.init()
    node = rclpy.create_node('keyboard_sender')
    link = MappingLink(node)
    pygame.init()
    try:
        run_loop(pygame, arguments, sender, link, node)
    except KeyboardInterrupt:
        pass
    finally:
        sender.stop()
        pygame.quit()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
