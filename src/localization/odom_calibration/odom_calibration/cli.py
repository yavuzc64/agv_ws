"""Command line entry: `ros2 run odom_calibration odom_calibration <test> [options]`.

Operator-facing messages are Turkish (field use); code and identifiers are English.
"""

import argparse
import datetime
import json
import math
import os
import shlex
import sys

from . import calibration, prompts, report, runlog, scenarios
from .motion import Limits
from .safety import SafetyConfig

DEFAULT_PARAMS = {"wheel_radius": 0.10, "track_width": 0.535, "gear_ratio": 15.0,
                  "max_motor_rpm": 600.0, "max_linear_vel": 0.5, "max_angular_vel": 1.0,
                  "linear_decel": 1.0, "angular_decel": 2.0}


def floats(text):
    return tuple(float(x) for x in text.split(",") if x.strip())


def build_parser():
    common = argparse.ArgumentParser(add_help=False)
    g = common.add_argument_group("ortak seçenekler")
    g.add_argument("--session", default=datetime.date.today().isoformat(),
                   help="oturum klasörü adı (varsayılan: bugünün tarihi); koşu numaraları devam eder")
    g.add_argument("--log-dir", default=runlog.default_log_root(), help="kayıt kökü (varsayılan ~/agv_ws/test_logs)")
    g.add_argument("--no-prompt", action="store_true",
                   help="fiziksel ölçümleri sorma (sonra: odom_calibration measure <koşu>)")
    g.add_argument("--yes", action="store_true", help="koşu öncesi Enter onayını atla (yalnızca sahte robotla!)")
    g.add_argument("--max-distance", type=float, default=4.5, help="başlangıçtan en fazla uzaklık, m (4.5)")
    g.add_argument("--time-limit", type=float, default=None, help="koşu süre sınırı, s (varsayılan: plandan hesaplanır)")
    g.add_argument("--allow-fast", action="store_true", help="0.45 m/s üstü hıza izin ver")
    g.add_argument("--latency", type=float, default=0.1, help="durma payına eklenen gecikme, s (0.1)")
    g.add_argument("--wheel-radius", type=float, default=None, help="sürücüden okunamazsa/ezmek için, m")
    g.add_argument("--track-width", type=float, default=None, help="sürücüden okunamazsa/ezmek için, m")
    g.add_argument("--driver-node", default="roboteq_driver", help="sürücü düğüm adı")

    p = argparse.ArgumentParser(
        prog="odom_calibration",
        description="Zemin testi senaryoları (odometri geri beslemeli) ve kalibrasyon yardımcıları.")
    sub = p.add_subparsers(dest="command", required=True)

    def add(name, help_):
        return sub.add_parser(name, parents=[common], help=help_, description=help_)

    a = add("t1", "T1 durağan gürültü ve sürüklenme")
    a.add_argument("--duration", type=float, default=60.0)
    a = add("t2", "T2 hız basamakları (süreye bağlı, ileri/geri dönüşümlü)")
    a.add_argument("--speeds", type=floats, default=(0.10, 0.20, 0.30, 0.40))
    a.add_argument("--repeat", type=int, default=2)
    a.add_argument("--hold", type=float, default=6.0)
    a = add("t3", "T3 düz mesafe (wheel_radius, sol/sağ)")
    a.add_argument("--distance", type=float, default=4.0)
    a.add_argument("--speed", type=float, default=0.20)
    a.add_argument("--repeat", type=int, default=3, help="her yön için tekrar")
    a.add_argument("--dir", choices=["both", "forward", "backward"], default="both")
    a = add("t4", "T4 yerinde dönüş (track_width)")
    a.add_argument("--rotations", type=float, default=2.0)
    a.add_argument("--rate", type=float, default=0.5)
    a.add_argument("--repeat", type=int, default=3, help="her yön için tekrar")
    a.add_argument("--dir", choices=["both", "ccw", "cw"], default="both")
    a = add("t5", "T5 UMBmark kare")
    a.add_argument("--side", type=float, default=3.0)
    a.add_argument("--laps", type=int, default=1)
    a.add_argument("--speed", type=float, default=0.20)
    a.add_argument("--rate", type=float, default=0.5)
    a.add_argument("--repeat", type=int, default=5, help="her yön için tekrar")
    a.add_argument("--dir", choices=["both", "ccw", "cw"], default="both")
    a = add("t6", "T6 hız bağımlılığı (düz mesafe, farklı hızlar)")
    a.add_argument("--speeds", type=floats, default=(0.10, 0.30, 0.40))
    a.add_argument("--distance", type=float, default=4.0)
    a.add_argument("--repeat", type=int, default=2, help="her hız için tekrar")
    a = add("t7", "T7 sabit yarıçaplı daire")
    a.add_argument("--speed", type=float, default=0.20)
    a.add_argument("--rate", type=float, default=0.30)
    a.add_argument("--turns", type=float, default=2.0)
    a.add_argument("--repeat", type=int, default=1, help="her yön için tekrar")
    a.add_argument("--dir", choices=["both", "ccw", "cw"], default="both")
    a = add("t8", "T8 durma testleri")
    a.add_argument("case", choices=["cut", "estop", "manual"],
                   help="cut: komut kesme; estop: emergency_stop servisi; manual: donanım e-stop/sürücü kill için kayıt")
    a.add_argument("--speeds", type=floats, default=(0.20, 0.40))
    a.add_argument("--repeat", type=int, default=1)
    a.add_argument("--drive-time", type=float, default=3.0)

    m = add("measure", "bitmiş bir koşuya fiziksel ölçümleri sonradan gir")
    m.add_argument("run", help="koşu adı, örn. T3_2")
    s = add("summary", "oturumdaki sonuçların özeti (ROS gerekmez)")
    s.add_argument("--all", action="store_true", help="tüm oturumları birleştir")
    return p


def make_specs(args):
    c = args.command
    if c == "t1":
        return scenarios.t1(args.duration)
    if c == "t2":
        return scenarios.t2(args.speeds, args.repeat, args.hold)
    if c == "t3":
        return scenarios.t3(args.distance, args.speed, args.repeat, args.dir)
    if c == "t4":
        return scenarios.t4(args.rotations, args.rate, args.repeat, args.dir)
    if c == "t5":
        return scenarios.t5(args.side, args.laps, args.speed, args.rate, args.repeat, args.dir)
    if c == "t6":
        return scenarios.t6(args.speeds, args.distance, args.repeat)
    if c == "t7":
        return scenarios.t7(args.speed, args.rate, args.turns, args.repeat, args.dir)
    if c == "t8":
        return scenarios.t8(args.case, args.speeds, args.repeat, args.drive_time)
    raise ValueError(c)


def session_path(args):
    return runlog.session_dir(args.log_dir, args.session)


def upsert_result(path, record):
    """results.jsonl holds one line per run; a re-measured run replaces its line."""
    rows = [r for r in runlog.read_jsonl(path) if r.get("name") != record["name"]]
    rows.append(record)
    with open(path, "w") as f:
        for r in rows:
            f.write(json.dumps(runlog.clean(r), sort_keys=True) + "\n")


def driver_params(node, args, say=print):
    """Driver parameters (as read from the node, else defaults) with command-line overrides."""
    read = node.read_driver_params() if node is not None else None
    params = dict(DEFAULT_PARAMS)
    if read:
        params.update(read)
        source = "sürücüden okundu"
    else:
        source = "VARSAYILAN (sürücü parametreleri okunamadı)"
    if args.wheel_radius:
        params["wheel_radius"] = args.wheel_radius
        source += ", wheel_radius elle"
    if args.track_width:
        params["track_width"] = args.track_width
        source += ", track_width elle"
    say(f"Parametreler ({source}): wheel_radius={params['wheel_radius']:.4f} m, "
        f"track_width={params['track_width']:.4f} m, gear_ratio={params['gear_ratio']:g}")
    return params, Limits.from_params(params, source)


def headline(summary, suggestion, say):
    fp = summary.get("final_pose")
    if fp:
        say(f"  Odom bitiş: x={fp['x']:.3f} m, y={fp['y']:.3f} m, yaw={math.degrees(fp['yaw_unwrapped_rad']):.2f}° "
            f"(süre {summary.get('duration_s', 0):.1f} s)")
    flags = summary.get("motor_flags_seen") or summary.get("fault_flags_seen")
    if flags:
        say(f"  DİKKAT bayraklar görüldü: motor={summary.get('motor_flags_seen')} fault={summary.get('fault_flags_seen')}")
    for seg in summary.get("segments") or []:
        if seg.get("odom_stop_distance_m") is not None:
            say(f"  {seg['name']}: odom durma {seg['odom_stop_distance_m'] * 100:.1f} cm, "
                f"{seg.get('odom_stop_time_s') or 0:.2f} s")
    if summary.get("final_fault_flags") not in (None, "none"):
        say(f"  DİKKAT koşu sonunda fault bayrağı duruyor: {summary['final_fault_flags']}")
    for k, v in (suggestion or {}).items():
        if isinstance(v, float):
            say(f"  {k}: {v:.5f}")
        elif k == "pose_error":
            items = [f"{kk}={vv:.4f}" for kk, vv in v.items() if vv is not None]
            if items:
                say("  poz hatası (odom - ölçülen): " + ", ".join(items))
        elif isinstance(v, (bool, str)):
            say(f"  {k}: {v}")


def run_session(specs, args, node, input_fn=input, say=print):
    """Execute the specs one by one. Returns 0 when all finished cleanly."""
    from .runner import CommandRefused, ExecConfig, PreflightError

    directory = session_path(args)
    params, limits = driver_params(node, args, say)
    say(f"Kayıt klasörü: {directory}")
    say(f"{len(specs)} koşu planlandı:")
    for i, s in enumerate(specs, 1):
        say(f"  {i}. {s.test}: {s.label}")
    for i, spec in enumerate(specs, 1):
        say(f"\n=== {spec.test} koşu {i}/{len(specs)}: {spec.label}")
        say("  Araç bu koşunun başlangıç konumunda olmalı (işaretler hazır). GERÇEK MOTOR HAREKET EDECEK.")
        if not args.yes:
            ans = input_fn("  E-stop elinde, çevre boş. Enter = başla, q = çık: ").strip().lower()
            if ans.startswith("q"):
                say("Çıkıldı.")
                return 1
        limit = args.time_limit or scenarios.estimate_duration(spec) * 1.5 + 30.0
        cfg = ExecConfig(safety=SafetyConfig(max_distance=args.max_distance, time_limit=limit),
                         latency=args.latency, allow_fast=args.allow_fast)
        try:
            outcome = node.execute(spec, cfg, limits, log=say)
        except (PreflightError, CommandRefused) as e:
            say(f"  BAŞLAMADI: {e}")
            return 2
        name = runlog.next_run_name(directory, spec.test)
        summary = runlog.clean(runlog.build_summary(outcome.rows, outcome.marks, outcome.completed,
                                                    outcome.abort_reason))
        runlog.write_csv(os.path.join(directory, name + ".csv"), outcome.rows)
        meta = dict(spec.meta, test=spec.test)
        record = {"name": name, "test": spec.test, "label": spec.label, "meta": meta,
                  "measure": spec.measure, "session": args.session,
                  "started": datetime.datetime.fromtimestamp(outcome.started).isoformat(timespec="seconds"),
                  "command": " ".join(shlex.quote(a) for a in sys.argv[1:]),
                  "params": params, "limits": limits.__dict__, "summary": summary,
                  "physical": None, "suggestion": calibration.suggest(
                      spec.measure, meta, summary, {}, params)}
        runlog.write_json(os.path.join(directory, name + ".json"), runlog.clean(record))
        if not outcome.completed:
            say(f"\n  *** KOŞU DURDURULDU: {outcome.abort_reason}")
            say(f"  Kaydedildi: {name} (kalan koşular iptal). Önce nedeni anla; gerekirse e-stop sonrası clear_faults.")
            upsert_result(os.path.join(directory, "results.jsonl"), record)
            return 3
        say(f"  Tamam. Kaydedildi: {name}.csv / {name}.json")
        if not args.no_prompt:
            record["physical"] = prompts.ask_form(spec.measure, input_fn, say)
            record["suggestion"] = calibration.suggest(spec.measure, meta, summary,
                                                       record["physical"], params)
            runlog.write_json(os.path.join(directory, name + ".json"), runlog.clean(record))
        headline(summary, record["suggestion"], say)
        upsert_result(os.path.join(directory, "results.jsonl"), record)
    say("\nBitti. Özet için: odom_calibration summary")
    return 0


def cmd_measure(args, input_fn=input, say=print):
    directory = session_path(args)
    path = os.path.join(directory, args.run + ".json")
    if not os.path.exists(path):
        say(f"Bulunamadı: {path}")
        return 2
    record = runlog.read_json(path)
    record["physical"] = prompts.ask_form(record["measure"], input_fn, say)
    record["suggestion"] = calibration.suggest(record["measure"], record["meta"], record["summary"],
                                               record["physical"], record["params"])
    runlog.write_json(path, runlog.clean(record))
    upsert_result(os.path.join(directory, "results.jsonl"), record)
    headline(record["summary"], record["suggestion"], say)
    return 0


def cmd_summary(args, say=print):
    records = []
    if args.all:
        for d in sorted(os.listdir(args.log_dir)) if os.path.isdir(args.log_dir) else []:
            records += runlog.read_jsonl(os.path.join(args.log_dir, d, "results.jsonl"))
    else:
        records = runlog.read_jsonl(os.path.join(session_path(args), "results.jsonl"))
    if not records:
        say("Sonuç yok.")
        return 1
    say(report.format_records(records))
    return 0


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.command == "summary":
        return cmd_summary(args)
    if args.command == "measure":
        try:
            return cmd_measure(args)
        except (KeyboardInterrupt, EOFError):
            print("\nÇıkıldı.")
            return 130
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    from .runner import RunnerNode

    # Ctrl+C must raise KeyboardInterrupt so the runner can send the zero commands itself.
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    node = RunnerNode(args.driver_node)
    try:
        return run_session(make_specs(args), args, node)
    except (KeyboardInterrupt, EOFError):
        print("\nÇıkıldı.")
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
