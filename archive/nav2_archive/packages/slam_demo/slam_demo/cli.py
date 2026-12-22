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

"""Saha komutlari: analyze, monitor, marks, walls, save."""

import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import subprocess
import sys
from typing import List, Optional

from ament_index_python.packages import get_package_share_directory
from odom_calibration.marks import pose_from_marks

from .session import logs_root, resolve_session

SERVICE_TIMEOUT_S = 60.0
"""Kayit komutlarinin bekleme suresi [s]."""
MAP_WAIT_S = 10.0
"""map_saver_cli'nin /map mesajini bekleme suresi [s]; varsayilan 2 sn harita yayinina yakin."""


def _command_analyze(args: argparse.Namespace) -> int:
    """Oturumun karnesini uretir.

    Args:
        args: Komut satiri.

    Returns:
        Cikis kodu.
    """
    from .report import analyze_session
    session_dir = resolve_session(logs_root(), args.session)
    thresholds = args.thresholds or os.path.join(
        get_package_share_directory('slam_demo'), 'config', 'thresholds.yaml')
    overall = analyze_session(session_dir, Path(thresholds))
    print(f'Genel durum: {overall}\nKarne: {session_dir / "karne.md"}')
    return 0


def _command_monitor(args: argparse.Namespace) -> int:
    """CPU ve RAM kaydini baslatir.

    Args:
        args: Komut satiri.

    Returns:
        Cikis kodu.
    """
    from .monitor import run_monitor
    run_monitor(Path(args.out), args.period)
    return 0


def _command_marks(args: argparse.Namespace) -> int:
    """Yerdeki bitis isaretlerinden pozu hesaplayip oturuma yazar.

    Args:
        args: Komut satiri.

    Returns:
        Cikis kodu; isaretler tutarsizsa 1.
    """
    session_dir = resolve_session(logs_root(), args.session)
    pose = pose_from_marks(args.track, tuple(args.left), tuple(args.right))
    (session_dir / 'marks.json').write_text(json.dumps(asdict(pose), indent=2))
    print(f'x={pose.x_m:.3f} m  y={pose.y_m:.3f} m  yon={pose.heading_deg:.2f} derece')
    if pose.is_consistent:
        return 0
    print(f'DIKKAT: isaret mesafesi {pose.track_mismatch_m * 1000:.1f} mm tutarsiz, tekrar olc.')
    return 1


def _command_walls(args: argparse.Namespace) -> int:
    """Lazer metre ve harita duvar mesafesi ciftlerini oturuma ekler.

    Args:
        args: Komut satiri.

    Returns:
        Cikis kodu.
    """
    session_dir = resolve_session(logs_root(), args.session)
    path = session_dir / 'walls.json'
    stored = json.loads(path.read_text()) if path.exists() else {'pairs': []}
    stored['pairs'] += [[args.pair[index], args.pair[index + 1]]
                        for index in range(0, len(args.pair), 2)]
    path.write_text(json.dumps(stored, indent=2))
    print(f'{len(stored["pairs"])} cift kayitli: {path}')
    return 0


def _save_map(session_dir: Path) -> bool:
    """Haritayi map_saver_cli ile .pgm ve .yaml olarak yazar.

    slam_toolbox'in save_map servisi kullanilmaz: sahte veriyle denemede kendi cagirdigi
    map_saver 2 sn'de zaman asimina ugradi, ayni anda dogrudan cagri basarili oldu.

    Args:
        session_dir: Oturum klasoru.

    Returns:
        Kayit basarili mi.
    """
    command = [
        'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(session_dir / 'map'),
        '--ros-args', '-p', 'map_subscribe_transient_local:=true',
        '-p', f'save_map_timeout:={MAP_WAIT_S}',
    ]
    try:
        return subprocess.run(command, timeout=SERVICE_TIMEOUT_S, check=False).returncode == 0
    except subprocess.TimeoutExpired:
        print('map_saver_cli zaman asimina ugradi')
        return False


def _save_pose_graph(session_dir: Path) -> bool:
    """Poz grafigini slam_toolbox servisiyle yazar.

    Args:
        session_dir: Oturum klasoru.

    Returns:
        Kayit basarili mi.
    """
    import rclpy
    from slam_toolbox.srv import SerializePoseGraph
    service = '/slam_toolbox/serialize_map'
    rclpy.init()
    node = rclpy.create_node('slam_demo_save')
    try:
        client = node.create_client(SerializePoseGraph, service)
        if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_S):
            print(f'{service} bulunamadi; slam_toolbox active mi?')
            return False
        request = SerializePoseGraph.Request()
        request.filename = str(session_dir / 'posegraph')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=SERVICE_TIMEOUT_S)
        return future.result() is not None and future.result().result == 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def _command_save(args: argparse.Namespace) -> int:
    """Haritayi ve poz grafigini oturuma kaydeder.

    Args:
        args: Komut satiri.

    Returns:
        Cikis kodu; kayit basarisizsa 1.
    """
    session_dir = resolve_session(logs_root(), args.session).resolve()
    failed = not _save_map(session_dir)
    failed = not _save_pose_graph(session_dir) or failed
    for name in ('map.pgm', 'map.yaml', 'posegraph.posegraph', 'posegraph.data'):
        present = (session_dir / name).exists()
        failed = failed or not present
        print(f'{"var " if present else "YOK "} {session_dir / name}')
    return 1 if failed else 0


def _build_parser() -> argparse.ArgumentParser:
    """Komut satiri ayristiricisini kurar.

    Returns:
        Ayristirici.
    """
    parser = argparse.ArgumentParser(prog='slam_demo', description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    analyze = commands.add_parser('analyze', help='karne, metrics.json ve grafikler')
    analyze.add_argument('session', help='oturum yolu veya senaryo adi (S3)')
    analyze.add_argument('--thresholds', help='esik dosyasi')
    analyze.set_defaults(handler=_command_analyze)
    resources = commands.add_parser('monitor', help='CPU ve RAM kaydi')
    resources.add_argument('--out', required=True, help='CSV yolu')
    resources.add_argument('--period', type=float, default=1.0, help='periyot [s]')
    resources.set_defaults(handler=_command_monitor)
    marks = commands.add_parser('marks', help='yerdeki bitis isaretlerini gir')
    marks.add_argument('session')
    marks.add_argument('--track', type=float, required=True, help='|A_sol A_sag| [m]')
    marks.add_argument('--left', type=float, nargs=2, required=True, metavar=('X', 'Y'))
    marks.add_argument('--right', type=float, nargs=2, required=True, metavar=('X', 'Y'))
    marks.set_defaults(handler=_command_marks)
    walls = commands.add_parser('walls', help='duvar mesafesi ciftlerini ekle')
    walls.add_argument('session')
    walls.add_argument('--pair', type=float, nargs=2, required=True, metavar=('LAZER', 'HARITA'),
                       help='lazer metre ve harita mesafesi [m]')
    walls.set_defaults(handler=_command_walls)
    save = commands.add_parser('save', help='haritayi ve poz grafigini kaydet')
    save.add_argument('session')
    save.set_defaults(handler=_command_save)
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    """Komutu calistirir.

    Args:
        argv: Argumanlar; verilmezse sys.argv.

    Returns:
        Cikis kodu.
    """
    args = _build_parser().parse_args(argv)
    try:
        return args.handler(args)
    except (FileNotFoundError, ValueError) as error:
        print(f'HATA: {error}', file=sys.stderr)
        return 2
