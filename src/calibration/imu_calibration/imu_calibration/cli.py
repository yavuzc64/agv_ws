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

"""Komut satiri: imu_calibration bias | scale | summary.

    ros2 run imu_calibration imu_calibration bias --duration 60
    ros2 run imu_calibration imu_calibration scale --dir ccw
    ros2 run imu_calibration imu_calibration summary

Operatore gosterilen mesajlar Turkcedir (saha kullanimi); kod ve tanimlayicilar Ingilizcedir.
"""

import argparse
import datetime
import sys
import threading
import time
from typing import Callable, List, Optional, Tuple

from . import gyro_stats, results, yaw_scale
from .frames import Vector
from .imu_source import DEFAULT_IMU_TOPIC, ImuSource

FIRST_SAMPLE_TIMEOUT = 15.0
"""Ilk IMU olcumunu ve TF'i beklemek icin azami sure [s]."""

MAX_TURN_WAIT = 1800.0
"""Donus kaydinin azami suresi [s]; operator Enter'i unutursa kayit kendiliginden biter."""


class Recorder(ImuSource):
    """Kayit acikken base_link yaw hizi orneklerini (zaman, hiz) biriktirir."""

    def __init__(self, imu_topic: str, base_frame: str) -> None:
        """Abonelikleri kurar ve bos kayit baslatir."""
        super().__init__('imu_calibration_cli', imu_topic, base_frame)
        self.recording = False
        self.data: List[Tuple[float, float]] = []

    def on_sample(self, stamp: float, gyro: Vector, msg: object) -> None:
        """Kayit aciksa yaw hizini listeye ekler."""
        if self.recording:
            self.data.append((stamp, gyro[2]))


def build_parser() -> argparse.ArgumentParser:
    """Komut satiri ayristiricisini kurar (bias, scale, summary)."""
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('--session', default=datetime.date.today().isoformat(),
                        help='oturum klasoru adi (varsayilan: bugunun tarihi)')
    common.add_argument('--log-dir', default=results.default_log_root(),
                        help='kayit koku (varsayilan ~/agv_ws/test_logs)')
    common.add_argument('--imu-topic', default=DEFAULT_IMU_TOPIC)
    common.add_argument('--base-frame', default='base_link')
    p = argparse.ArgumentParser(prog='imu_calibration',
                                description='D455 jiroskop bias ve yaw olcegi kalibrasyonu.')
    sub = p.add_subparsers(dest='command', required=True)
    b = sub.add_parser('bias', parents=[common], help='robot dururken jiroskop bias ve gurultusu')
    b.add_argument('--duration', type=float, default=60.0, help='kayit suresi, s (60)')
    b.add_argument('--max-std', type=float, default=gyro_stats.DEFAULT_MAX_STD,
                   help='duragan sayilmak icin en buyuk standart sapma, rad/s')
    s = sub.add_parser('scale', parents=[common],
                       help='yerinde donus sirasinda IMU yaw olcegi ve isareti')
    s.add_argument('--dir', choices=['ccw', 'cw'], default=None, help='donus yonu')
    s.add_argument('--turns', type=int, default=None, help='sayilan tam tur')
    s.add_argument('--residual', type=float, default=None, help='kalan aci, derece')
    s.add_argument('--bias', type=float, default=None,
                   help='dusulecek bias, rad/s (varsayilan: oturumdaki bias ortalamasi)')
    sub.add_parser('summary', parents=[common], help='oturumdaki sonuclarin ozeti (ROS gerekmez)')
    return p


def spin_for(node: Recorder, seconds: float, say: Callable[[str], None] = print,
             progress: bool = True) -> None:
    """Dugumu `seconds` boyunca donderir; 10 sn'de bir ilerleme yazar."""
    import rclpy
    end = time.monotonic() + seconds
    next_note = time.monotonic() + 10.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if progress and time.monotonic() >= next_note:
            say(f'  ... {int(end - time.monotonic())} sn kaldi, {len(node.data)} ornek')
            next_note += 10.0


def wait_first_sample(node: Recorder, say: Callable[[str], None]) -> bool:
    """IMU olcumu ve TF gelene kadar bekler; gelmezse False doner."""
    import rclpy
    say('IMU ve TF bekleniyor...')
    end = time.monotonic() + FIRST_SAMPLE_TIMEOUT
    while time.monotonic() < end and node.samples == 0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.samples == 0:
        say(f'IMU verisi gelmedi ({node.get_parameter("imu_topic").value}): kamera calisiyor mu '
            '(ros2 launch realsense_bringup realsense.launch.py), TF base_link <- '
            'camera_imu_optical_frame var mi (robot_state_publisher)?')
        return False
    return True


def now_iso() -> str:
    """Simdiki zamani saniye duyarliginda ISO bicimde verir."""
    return datetime.datetime.now().isoformat(timespec='seconds')


def cmd_bias(args: argparse.Namespace, node: Recorder,
             say: Callable[[str], None] = print) -> int:
    """Hareketsiz robotla gyro bias kaydi alir, yazar ve kaydeder.

    Returns:
        Duragan pencere ise 0; IMU yoksa 2; robot kipirdadi/ornek az ise 3.
    """
    if not wait_first_sample(node, say):
        return 2
    say(f'Robot HAREKETSIZ olmali (e-stop elde, motorlara komut yok). {args.duration:.0f} sn '
        'kayit basliyor.')
    started = now_iso()
    node.data.clear()
    node.recording = True
    spin_for(node, args.duration, say)
    node.recording = False
    res = gyro_stats.estimate_bias(node.data, args.max_std)
    say(f'bias {res.bias:+.6f} rad/s ({res.drift_deg_per_min:+.2f} derece/dk), '
        f'std {res.std:.6f} rad/s, {res.n} ornek / {res.duration:.1f} s '
        f'(~{res.n / max(res.duration, 1e-9):.0f} Hz)')
    record = {'bias_rad_s': res.bias, 'std_rad_s': res.std, 'variance': res.variance,
              'n': res.n, 'duration_s': res.duration, 'drift_deg_per_min': res.drift_deg_per_min,
              'stationary': res.stationary, 'reason': res.reason, 'started': started,
              'imu_topic': args.imu_topic, 'base_frame': args.base_frame}
    path = results.save_json(results.session_dir(args.log_dir, args.session), 'imu_bias', record)
    say(f'Kaydedildi: {path}')
    if not res.stationary:
        say(f'*** SAYILMADI: {res.reason}. Robotu sabitleyip yeniden deneyin.')
        return 3
    say('Sonraki: scale komutu ya da: ' + results.apply_command(res.bias, None, res.variance))
    return 0


def session_bias(args: argparse.Namespace) -> Optional[float]:
    """Oturumdaki duragan bias kayitlarinin ortalamasini verir; kayit yoksa None."""
    directory = results.session_dir(args.log_dir, args.session)
    runs = results.load_all(directory, 'imu_bias')
    good = [r['bias_rad_s'] for r in runs if r.get('stationary')]
    return results.mean_std(good)[0]


def ask(prompt: str, kind: Callable[[str], object], input_fn: Callable[[str], str] = input):
    """Gecerli bir deger girilene kadar sorar; ondalik virgulu kabul eder."""
    while True:
        try:
            return kind(input_fn(prompt).strip().replace(',', '.'))
        except ValueError:
            print('  Anlasilmadi, tekrar girin.')


def record_turn(node: Recorder, say: Callable[[str], None],
                input_fn: Callable[[str], str]) -> None:
    """Enter ile baslar, Enter ile biten donus kaydini node.data'ya alir."""
    import rclpy
    input_fn('Robot donusun baslangicinda. Enter = kaydi baslat: ')
    node.data.clear()
    node.recording = True
    say('KAYITTA. Robotu simdi yerinde dondurun (ornegin baska terminalde: oc t4).')
    stop = threading.Event()
    threading.Thread(target=lambda: (input_fn('Donus bitince Enter: '), stop.set()),
                     daemon=True).start()
    end = time.monotonic() + MAX_TURN_WAIT
    while not stop.is_set() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.recording = False


def cmd_scale(args: argparse.Namespace, node: Recorder, say: Callable[[str], None] = print,
              input_fn: Callable[[str], str] = input) -> int:
    """Yerinde donus kaydindan IMU yaw olcegini ve isaretini hesaplar ve kaydeder.

    Returns:
        Olcek hesaplandiysa ve isaret dogruysa 0; IMU yoksa 2; isaret ters ya da donus kucukse 3.
    """
    if not wait_first_sample(node, say):
        return 2
    bias = args.bias if args.bias is not None else session_bias(args)
    if bias is None:
        say('UYARI: bias kaydi yok, 0 kullaniliyor (once: imu_calibration bias).')
        bias = 0.0
    started = now_iso()
    record_turn(node, say, input_fn)
    direction = args.dir or ask('Donus yonu (ccw = sola, cw = saga): ',
                                lambda s: s if s in ('ccw', 'cw') else 1 / 0, input_fn)
    turns = args.turns if args.turns is not None else ask('Sayilan TAM tur: ', int, input_fn)
    residual = args.residual if args.residual is not None else ask(
        'Tam turlardan sonra kalan aci (derece, donus yonunde): ', float, input_fn)
    imu = yaw_scale.integrate_rate(node.data, bias)
    real = yaw_scale.real_angle(turns, residual, direction)
    try:
        res = yaw_scale.compute_scale(imu, real)
    except ValueError as error:
        say(f'*** HESAPLANAMADI: {error}')
        return 3
    return finish_scale(args, node, res, direction, bias, started, say)


def finish_scale(args: argparse.Namespace, node: Recorder, res: yaw_scale.ScaleResult,
                 direction: str, bias: float, started: str,
                 say: Callable[[str], None]) -> int:
    """Olcek sonucunu yazar ve kaydeder; isaret terse 3 doner."""
    import math
    record = {'direction': direction, 'imu_deg': math.degrees(res.imu_rad),
              'real_deg': math.degrees(res.real_rad), 'scale': res.scale,
              'sign_ok': res.sign_ok, 'bias_used_rad_s': bias, 'n': len(node.data),
              'started': started, 'imu_topic': args.imu_topic, 'base_frame': args.base_frame}
    path = results.save_json(results.session_dir(args.log_dir, args.session), 'imu_scale', record)
    say(f'IMU {record["imu_deg"]:+.1f} derece, gercek {record["real_deg"]:+.1f} derece '
        f'-> olcek {res.scale:.4f}. Kaydedildi: {path}')
    if not res.sign_ok:
        say('*** ISARET TERS: IMU ve gercek donus zit yonde. Bu bir olcek degil eksen/TF '
            'hatasidir (camera.pitch/roll, optik cerceve); dogrulanmadan olcek uygulamayin.')
        return 3
    return 0


def cmd_summary(args: argparse.Namespace, say: Callable[[str], None] = print) -> int:
    """Oturumun bias ve olcek ozetini yazar; ROS gerekmez.

    Returns:
        Kayit varsa 0, yoksa 1.
    """
    directory = results.session_dir(args.log_dir, args.session)
    lines = results.format_summary(results.load_all(directory, 'imu_bias'),
                                   results.load_all(directory, 'imu_scale'))
    for line in lines:
        say(line)
    return 1 if lines == ['Sonuc yok.'] else 0


def main(argv: Optional[List[str]] = None) -> int:
    """Komut satirini ayristirir ve ilgili komutu calistirir.

    Returns:
        Cikis kodu.
    """
    args = build_parser().parse_args(argv)
    if args.command == 'summary':
        return cmd_summary(args)
    import rclpy
    rclpy.init(args=None)
    node = Recorder(args.imu_topic, args.base_frame)
    try:
        if args.command == 'bias':
            return cmd_bias(args, node)
        return cmd_scale(args, node)
    except (KeyboardInterrupt, EOFError):
        print('\nCikildi.')
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
