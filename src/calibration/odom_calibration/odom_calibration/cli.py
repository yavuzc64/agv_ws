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

"""Komut satiri girisi: `ros2 run odom_calibration odom_calibration <test> [secenekler]`.

Operatore gosterilen mesajlar Turkcedir (saha kullanimi); kod ve tanimlayicilar Ingilizcedir.
"""

import argparse
import datetime
import json
import math
import os
import shlex
import sys
from typing import Callable, List, Optional, Tuple

from . import calibration, pen_session, prompts, report, runlog, scenarios, umbmark
from .motion import Limits
from .safety import SafetyConfig

DEFAULT_PARAMS = {'wheel_radius': 0.10, 'track_width': 0.535, 'gear_ratio': 15.0,
                  'max_motor_rpm': 600.0, 'max_linear_vel': 0.5, 'max_angular_vel': 1.0,
                  'linear_decel': 1.0, 'angular_decel': 2.0}
"""Surucu parametreleri okunamazsa kullanilan varsayilanlar."""


def floats(text: str) -> Tuple[float, ...]:
    """Virgullu sayi listesini (argparse tur donusturucusu) demete cevirir."""
    return tuple(float(x) for x in text.split(',') if x.strip())


def lidar_pose(text: str) -> Tuple[float, ...]:
    """--lidar-pose degerini (x, y, yaw_derece) demetine cevirir; uc sayi degilse reddeder."""
    values = floats(text)
    if len(values) != 3:
        raise argparse.ArgumentTypeError('x,y,yaw_derece biciminde uc sayi gerekli')
    return values


def _add_common_options() -> argparse.ArgumentParser:
    """Tum alt komutlarin paylastigi secenekleri tanimlar."""
    common = argparse.ArgumentParser(add_help=False)
    g = common.add_argument_group('ortak secenekler')
    g.add_argument('--session', default=datetime.date.today().isoformat(),
                   help='oturum klasoru adi (varsayilan: bugunun tarihi); '
                        'kosu numaralari devam eder')
    g.add_argument('--log-dir', default=runlog.default_log_root(),
                   help='kayit koku (varsayilan ~/agv_ws/test_logs)')
    g.add_argument('--no-prompt', action='store_true',
                   help='fiziksel olcumleri sorma (sonra: odom_calibration measure <kosu>)')
    g.add_argument('--yes', action='store_true',
                   help='kosu oncesi Enter onayini atla (yalnizca sahte robotla!)')
    g.add_argument('--max-distance', type=float, default=4.5,
                   help='baslangictan en fazla uzaklik, m (4.5)')
    g.add_argument('--time-limit', type=float, default=None,
                   help='kosu sure siniri, s (varsayilan: plandan hesaplanir)')
    g.add_argument('--allow-fast', action='store_true', help='0.45 m/s ustu hiza izin ver')
    g.add_argument('--latency', type=float, default=0.1,
                   help='durma payina eklenen gecikme, s (0.1)')
    g.add_argument('--wheel-radius', type=float, default=None,
                   help='surucuden okunamazsa/ezmek icin, m')
    g.add_argument('--track-width', type=float, default=None,
                   help='surucuden okunamazsa/ezmek icin, m')
    g.add_argument('--driver-node', default='roboteq_driver', help='surucu dugum adi')
    g.add_argument('--lidar-pose', type=lidar_pose, default=None, metavar='X,Y,YAW',
                   help='T5 kalem olcumu icin lidar montaji, m,m,derece '
                        '(varsayilan: robot.yaml lidar)')
    return common


def _add_test_commands(add: Callable[[str, str], argparse.ArgumentParser]) -> None:
    """T1..T8 alt komutlarini ve seceneklerini tanimlar."""
    a = add('t1', 'T1 duragan gurultu ve suruklenme')
    a.add_argument('--duration', type=float, default=60.0)
    a = add('t2', 'T2 hiz basamaklari (sureye bagli, ileri/geri donusumlu)')
    a.add_argument('--speeds', type=floats, default=(0.10, 0.20, 0.30, 0.40))
    a.add_argument('--repeat', type=int, default=2)
    a.add_argument('--hold', type=float, default=6.0)
    a = add('t3', 'T3 duz mesafe (wheel_radius, sol/sag)')
    a.add_argument('--distance', type=float, default=4.0)
    a.add_argument('--speed', type=float, default=0.20)
    a.add_argument('--repeat', type=int, default=3, help='her yon icin tekrar')
    a.add_argument('--dir', choices=['both', 'forward', 'backward'], default='both')
    a = add('t4', 'T4 yerinde donus (track_width)')
    a.add_argument('--rotations', type=float, default=2.0)
    a.add_argument('--rate', type=float, default=0.5)
    a.add_argument('--repeat', type=int, default=3, help='her yon icin tekrar')
    a.add_argument('--dir', choices=['both', 'ccw', 'cw'], default='both')
    a = add('t5', 'T5 UMBmark kare')
    a.add_argument('--side', type=float, default=3.0)
    a.add_argument('--laps', type=int, default=1)
    a.add_argument('--speed', type=float, default=0.20)
    a.add_argument('--rate', type=float, default=0.5)
    a.add_argument('--repeat', type=int, default=5, help='her yon icin tekrar')
    a.add_argument('--dir', choices=['both', 'ccw', 'cw'], default='both')
    a = add('t6', 'T6 hiz bagimliligi (duz mesafe, farkli hizlar)')
    a.add_argument('--speeds', type=floats, default=(0.10, 0.30, 0.40))
    a.add_argument('--distance', type=float, default=4.0)
    a.add_argument('--repeat', type=int, default=2, help='her hiz icin tekrar')
    a = add('t7', 'T7 sabit yaricapli daire')
    a.add_argument('--speed', type=float, default=0.20)
    a.add_argument('--rate', type=float, default=0.30)
    a.add_argument('--turns', type=float, default=2.0)
    a.add_argument('--repeat', type=int, default=1, help='her yon icin tekrar')
    a.add_argument('--dir', choices=['both', 'ccw', 'cw'], default='both')
    a = add('t8', 'T8 durma testleri')
    a.add_argument('case', choices=['cut', 'estop', 'manual'],
                   help='cut: komut kesme; estop: emergency_stop servisi; '
                        'manual: donanim e-stop/surucu kill icin kayit')
    a.add_argument('--speeds', type=floats, default=(0.20, 0.40))
    a.add_argument('--repeat', type=int, default=1)
    a.add_argument('--drive-time', type=float, default=3.0)


def build_parser() -> argparse.ArgumentParser:
    """Komut satiri ayristiricisini kurar (T1..T8, measure, summary)."""
    common = _add_common_options()
    p = argparse.ArgumentParser(
        prog='odom_calibration',
        description='Zemin testi senaryolari (odometri geri beslemeli) ve kalibrasyon '
                    'yardimcilari.')
    sub = p.add_subparsers(dest='command', required=True)

    def add(name: str, help_: str) -> argparse.ArgumentParser:
        return sub.add_parser(name, parents=[common], help=help_, description=help_)

    def add_test(name: str, help_: str) -> argparse.ArgumentParser:
        parser = add(name, help_)
        parser.add_argument('--from', dest='start_from', type=int, default=1, metavar='N',
                            help='plandaki N. kosudan basla, ondan oncekileri atla '
                                 '(arac N. kosunun baslangic konumunda olmali)')
        return parser

    _add_test_commands(add_test)
    m = add('measure', 'bitmis bir kosuya fiziksel olcumleri sonradan gir')
    m.add_argument('run', help='kosu adi, orn. T3_2')
    s = add('summary', 'oturumdaki sonuclarin ozeti (ROS gerekmez)')
    s.add_argument('--all', action='store_true', help='tum oturumlari birlestir')
    u = add('umbmark', 'T5 CW/CCW kare verisinden iz genisligi ve yaricap orani (ROS gerekmez)')
    u.add_argument('--all', action='store_true', help='tum oturumlari birlestir')
    return p


def make_specs(args: argparse.Namespace) -> List[scenarios.RunSpec]:
    """Komuta karsilik gelen kosu listesini uretir.

    Args:
        args: Ayristirilmis komut satiri.

    Returns:
        Kosu listesi.

    Raises:
        ValueError: Komut bir test degilse.
    """
    c = args.command
    if c == 't1':
        return scenarios.t1(args.duration)
    if c == 't2':
        return scenarios.t2(args.speeds, args.repeat, args.hold)
    if c == 't3':
        return scenarios.t3(args.distance, args.speed, args.repeat, args.dir)
    if c == 't4':
        return scenarios.t4(args.rotations, args.rate, args.repeat, args.dir)
    if c == 't5':
        return scenarios.t5(args.side, args.laps, args.speed, args.rate, args.repeat, args.dir)
    if c == 't6':
        return scenarios.t6(args.speeds, args.distance, args.repeat)
    if c == 't7':
        return scenarios.t7(args.speed, args.rate, args.turns, args.repeat, args.dir)
    if c == 't8':
        return scenarios.t8(args.case, args.speeds, args.repeat, args.drive_time)
    raise ValueError(c)


def session_path(args: argparse.Namespace) -> str:
    """Oturum klasorunu olusturur ve yolunu verir."""
    return runlog.session_dir(args.log_dir, args.session)


def resolve_start(args: argparse.Namespace, count: int) -> int:
    """--from degerini dogrular ve ilk kosulacak kosunun numarasini (1'den) verir.

    Args:
        args: Ayristirilmis komut satiri.
        count: Plandaki kosu sayisi.

    Returns:
        Ilk kosulacak kosunun numarasi.

    Raises:
        ValueError: Numara 1 ile kosu sayisi arasinda degilse.
    """
    first = getattr(args, 'start_from', 1)
    if not 1 <= first <= count:
        raise ValueError(f'--from {first} gecersiz: plan 1..{count} arasi {count} kosu iceriyor')
    return first


def upsert_result(path: str, record: dict) -> None:
    """Sonucu results.jsonl'e yazar.

    Dosyada kosu basina tek satir tutulur; yeniden olculen kosunun satiri degisir.
    """
    rows = [r for r in runlog.read_jsonl(path) if r.get('name') != record['name']]
    rows.append(record)
    with open(path, 'w') as f:
        for r in rows:
            f.write(json.dumps(runlog.clean(r), sort_keys=True) + '\n')


def driver_params(node: Optional[object], args: argparse.Namespace,
                  say: Callable[[str], None] = print) -> Tuple[dict, Limits]:
    """Surucu parametrelerini okur (okunamazsa varsayilan) ve komut satiri degerlerini uygular.

    Args:
        node: RunnerNode ya da None (surucu okunmaz).
        args: Ayristirilmis komut satiri (--wheel-radius, --track-width).
        say: Mesaj yazan fonksiyon.

    Returns:
        (parametre sozlugu, surucu sinirlari).
    """
    read = node.read_driver_params() if node is not None else None
    params = dict(DEFAULT_PARAMS)
    if read:
        params.update(read)
        source = 'surucuden okundu'
    else:
        source = 'VARSAYILAN (surucu parametreleri okunamadi)'
    if args.wheel_radius:
        params['wheel_radius'] = args.wheel_radius
        source += ', wheel_radius elle'
    if args.track_width:
        params['track_width'] = args.track_width
        source += ', track_width elle'
    say(f'Parametreler ({source}): wheel_radius={params["wheel_radius"]:.4f} m, '
        f'track_width={params["track_width"]:.4f} m, gear_ratio={params["gear_ratio"]:g}')
    return params, Limits.from_params(params, source)


def headline(summary: dict, suggestion: Optional[dict], say: Callable[[str], None]) -> None:
    """Kosu sonunda operatore kisa sonucu ve onerileri yazar."""
    fp = summary.get('final_pose')
    if fp:
        yaw_deg = math.degrees(fp['yaw_unwrapped_rad'])
        say(f'  Odom bitis: x={fp["x"]:.3f} m, y={fp["y"]:.3f} m, yaw={yaw_deg:.2f} derece '
            f'(sure {summary.get("duration_s", 0):.1f} s)')
    flags = summary.get('motor_flags_seen') or summary.get('fault_flags_seen')
    if flags:
        say(f'  DIKKAT bayraklar goruldu: motor={summary.get("motor_flags_seen")} '
            f'fault={summary.get("fault_flags_seen")}')
    for seg in summary.get('segments') or []:
        if seg.get('odom_stop_distance_m') is not None:
            say(f'  {seg["name"]}: odom durma {seg["odom_stop_distance_m"] * 100:.1f} cm, '
                f'{seg.get("odom_stop_time_s") or 0:.2f} s')
    if summary.get('final_fault_flags') not in (None, 'none'):
        say(f'  DIKKAT kosu sonunda fault bayragi duruyor: {summary["final_fault_flags"]}')
    for k, v in (suggestion or {}).items():
        if isinstance(v, float):
            say(f'  {k}: {v:.5f}')
        elif k == 'pose_error':
            items = [f'{kk}={vv:.4f}' for kk, vv in v.items() if vv is not None]
            if items:
                say('  poz hatasi (odom - olculen): ' + ', '.join(items))
        elif isinstance(v, (bool, str)):
            say(f'  {k}: {v}')


def ask_physical(measure: str, meta: dict, pen_start: Optional[tuple],
                 mount: Optional[object], input_fn: Callable[[str], str],
                 say: Callable[[str], None]) -> dict:
    """Kosu sonunda formun olcumlerini sorar; T5'te kalem okumalarini kullanir."""
    if measure == prompts.PEN_FORM:
        return prompts.ask_pens(pen_start, mount, input_fn, say)
    return prompts.ask_form(measure, input_fn, say, meta)


def run_session(specs: List[scenarios.RunSpec], args: argparse.Namespace, node: object,
                input_fn: Callable[[str], str] = input,
                say: Callable[[str], None] = print) -> int:
    """Kosulari tek tek yurutur, kaydeder ve operatordan olcum ister.

    Args:
        specs: Yurutulecek kosular.
        args: Ayristirilmis komut satiri.
        node: RunnerNode.
        input_fn: Girdi okuyucu (testlerde degistirilir).
        say: Mesaj yazan fonksiyon.

    Returns:
        Hepsi temiz bittiyse 0; operator cikarsa 1; baslamadiysa 2; bir kosu durdurulduysa 3.
    """
    from .runner import CommandRefused, ExecConfig, PreflightError

    try:
        first = resolve_start(args, len(specs))
    except ValueError as e:
        say(f'  BASLAMADI: {e}')
        return 2
    directory = session_path(args)
    params, limits = driver_params(node, args, say)
    say(f'Kayit klasoru: {directory}')
    say(f'{len(specs)} kosu planlandi:')
    for i, s in enumerate(specs, 1):
        say(f'  {i}. {s.test}: {s.label}')
    if first > 1:
        say(f'Plandaki ilk {first - 1} kosu atlaniyor (--from {first}).')
    uses_pens = not args.no_prompt and any(s.measure == prompts.PEN_FORM for s in specs)
    mount = pen_session.resolve_lidar_mount(args.lidar_pose, input_fn, say) if uses_pens else None
    chain = pen_session.read_chain(directory) if uses_pens else None
    for i, spec in enumerate(specs, 1):
        if i < first:
            continue
        say(f'\n=== {spec.test} kosu {i}/{len(specs)}: {spec.label}')
        say('  Arac bu kosunun baslangic konumunda olmali (isaretler hazir). '
            'GERCEK MOTOR HAREKET EDECEK.')
        if uses_pens:
            chain = pen_session.prepare_start(directory, chain, spec.meta, mount, input_fn, say)
        if not args.yes:
            ans = input_fn('  E-stop elinde, cevre bos. Enter = basla, q = cik: ').strip().lower()
            if ans.startswith('q'):
                say('Cikildi.')
                return 1
        limit = args.time_limit or scenarios.estimate_duration(spec) * 1.5 + 30.0
        cfg = ExecConfig(safety=SafetyConfig(max_distance=args.max_distance, time_limit=limit),
                         latency=args.latency, allow_fast=args.allow_fast)
        try:
            outcome = node.execute(spec, cfg, limits, log=say)
        except (PreflightError, CommandRefused) as e:
            say(f'  BASLAMADI: {e}')
            return 2
        name = runlog.next_run_name(directory, spec.test)
        summary = runlog.clean(runlog.build_summary(
            outcome.rows, outcome.marks, outcome.completed, outcome.abort_reason))
        runlog.write_csv(os.path.join(directory, name + '.csv'), outcome.rows)
        meta = dict(spec.meta, test=spec.test)
        started = datetime.datetime.fromtimestamp(outcome.started).isoformat(timespec='seconds')
        record = {'name': name, 'test': spec.test, 'label': spec.label, 'meta': meta,
                  'measure': spec.measure, 'session': args.session, 'started': started,
                  'command': ' '.join(shlex.quote(a) for a in sys.argv[1:]),
                  'params': params, 'limits': limits.__dict__, 'summary': summary,
                  'physical': None, 'suggestion': calibration.suggest(
                      spec.measure, meta, summary, {}, params)}
        runlog.write_json(os.path.join(directory, name + '.json'), runlog.clean(record))
        if not outcome.completed:
            if spec.measure == prompts.PEN_FORM:
                pen_session.write_chain(directory, None, f'{name} durduruldu')
            say(f'\n  *** KOSU DURDURULDU: {outcome.abort_reason}')
            say(f'  Kaydedildi: {name} (kalan kosular iptal). Once nedeni anla; '
                'gerekirse e-stop sonrasi clear_faults.')
            upsert_result(os.path.join(directory, 'results.jsonl'), record)
            return 3
        say(f'  Tamam. Kaydedildi: {name}.csv / {name}.json')
        if not args.no_prompt:
            record['physical'] = ask_physical(spec.measure, meta, chain, mount, input_fn, say)
            record['suggestion'] = calibration.suggest(spec.measure, meta, summary,
                                                       record['physical'], params)
            runlog.write_json(os.path.join(directory, name + '.json'), runlog.clean(record))
        if spec.measure == prompts.PEN_FORM:
            chain = pen_session.chain_end(record['physical'])
            pen_session.write_chain(directory, chain, name if chain else f'{name} olculmedi')
        headline(summary, record['suggestion'], say)
        upsert_result(os.path.join(directory, 'results.jsonl'), record)
    say('\nBitti. Ozet icin: odom_calibration summary')
    return 0


def cmd_measure(args: argparse.Namespace, input_fn: Callable[[str], str] = input,
                say: Callable[[str], None] = print) -> int:
    """Bitmis bir kosuya fiziksel olcumleri sonradan girer ve onerileri yeniler.

    Returns:
        Basariliysa 0; kosu kaydi yoksa 2.
    """
    directory = session_path(args)
    path = os.path.join(directory, args.run + '.json')
    if not os.path.exists(path):
        say(f'Bulunamadi: {path}')
        return 2
    record = runlog.read_json(path)
    if record['measure'] == prompts.PEN_FORM:
        record['physical'] = pen_session.measure_later(record.get('physical'), args.lidar_pose,
                                                       input_fn, say)
    else:
        record['physical'] = prompts.ask_form(record['measure'], input_fn, say, record['meta'])
    record['suggestion'] = calibration.suggest(record['measure'], record['meta'],
                                               record['summary'], record['physical'],
                                               record['params'])
    runlog.write_json(path, runlog.clean(record))
    upsert_result(os.path.join(directory, 'results.jsonl'), record)
    headline(record['summary'], record['suggestion'], say)
    return 0


def load_records(args: argparse.Namespace) -> List[dict]:
    """Oturumun (ya da --all ile tum oturumlarin) results.jsonl kayitlarini okur."""
    if not args.all:
        return runlog.read_jsonl(os.path.join(session_path(args), 'results.jsonl'))
    records: List[dict] = []
    for d in sorted(os.listdir(args.log_dir)) if os.path.isdir(args.log_dir) else []:
        records += runlog.read_jsonl(os.path.join(args.log_dir, d, 'results.jsonl'))
    return records


def cmd_umbmark(args: argparse.Namespace, say: Callable[[str], None] = print) -> int:
    """T5 kosularindan UMBmark onerisini hesaplar ve yazar; ROS gerekmez.

    Durdurulmus kosular ve konum olcumu girilmemis kosular dahil edilmez. Farkli geometriyle
    (yaricap ya da iz) surulmus kosular karistirilmaz.

    Returns:
        Oneri uretildiyse 0; iki yonde de olcumlu kosu yoksa ya da geometri karisiksa 1.
    """
    runs = [r for r in load_records(args) if r.get('test') == 'T5'
            and (r.get('summary') or {}).get('completed') is not False]
    groups: dict = {'cw': [], 'ccw': []}
    for r in runs:
        err = (r.get('suggestion') or {}).get('pose_error') or {}
        direction = (r.get('meta') or {}).get('direction')
        if direction in groups and err.get('dx_m') is not None and err.get('dy_m') is not None:
            groups[direction].append(err)
    if not groups['cw'] or not groups['ccw']:
        say(f'UMBmark icin iki yonde de olcumlu T5 kosusu gerekli (CW: {len(groups["cw"])}, '
            f'CCW: {len(groups["ccw"])}). Olcum girmek icin: odom_calibration measure T5_n')
        return 1
    geometry = {(round(r['params']['wheel_radius'], 6), round(r['params']['track_width'], 6))
                for r in runs if r.get('params')}
    if len(geometry) > 1:
        say(f'T5 kosulari farkli geometriyle surulmus {sorted(geometry)}; tek oturum secin '
            '(--session) ve yalnizca ayni geometrideki kosulari kullanin.')
        return 1
    radius, track = next(iter(geometry)) if geometry else (
        DEFAULT_PARAMS['wheel_radius'], DEFAULT_PARAMS['track_width'])
    meta = runs[0].get('meta') or {}
    result = umbmark.fit_umbmark(groups['cw'], groups['ccw'], float(meta.get('side_m', 3.0)),
                                 radius, track, int(meta.get('laps', 1)))
    for line in umbmark.format_result(result, radius, track):
        say(line)
    return 0


def cmd_summary(args: argparse.Namespace, say: Callable[[str], None] = print) -> int:
    """Oturumun (ya da --all ile tum oturumlarin) sonuc ozetini yazar; ROS gerekmez.

    Returns:
        Sonuc varsa 0, yoksa 1.
    """
    records = load_records(args)
    if not records:
        say('Sonuc yok.')
        return 1
    say(report.format_records(records))
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    """Komut satirini ayristirir ve ilgili komutu calistirir.

    Args:
        argv: Argumanlar; None ise sys.argv kullanilir.

    Returns:
        Cikis kodu.
    """
    args = build_parser().parse_args(argv)
    if args.command == 'summary':
        return cmd_summary(args)
    if args.command == 'umbmark':
        return cmd_umbmark(args)
    if args.command == 'measure':
        try:
            return cmd_measure(args)
        except (KeyboardInterrupt, EOFError):
            print('\nCikildi.')
            return 130
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    from .runner import RunnerNode

    # Ctrl+C KeyboardInterrupt firlatmali ki kosucu sifir komutlari kendisi gonderebilsin.
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    node = RunnerNode(args.driver_node)
    try:
        return run_session(make_specs(args), args, node)
    except (KeyboardInterrupt, EOFError):
        print('\nCikildi.')
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
