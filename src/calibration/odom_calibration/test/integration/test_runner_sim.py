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

"""Kosucu, ic icine calisan sahte robota karsi (donanim ve seri port yok)."""

import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Callable, Iterator

from geometry_msgs.msg import Twist
from odom_calibration import calibration, cli, runlog, scenarios
from odom_calibration.fake_robot import FakeRobot
from odom_calibration.motion import Limits, Segment
from odom_calibration.runner import CommandRefused, ExecConfig, PreflightError, RunnerNode
from odom_calibration.safety import SafetyConfig, Snapshot
from odom_calibration.scenarios import RunSpec
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node


class Rig:
    """Testin kurdugu sahte robot, dugumler ve ayarlar icin duz bir tutucu."""


@pytest.fixture()
def rig() -> Iterator[Rig]:
    """Sahte robotu, kosucu dugumunu ve komut dinleyicisini ayri bir ROS alaninda kurar."""
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_DOMAIN_ID'] = '92'
    rclpy.init(args=['--ros-args', '-p', 'true_radius_left:=0.098',
                     '-p', 'true_radius_right:=0.099', '-p', 'true_track:=0.55'])
    r = Rig()
    r.robot = FakeRobot()
    r.sniffer = Node('cmd_sniffer')
    r.cmds = []
    r.sniffer.create_subscription(Twist, 'cmd_vel', lambda m: r.cmds.append(
        (time.monotonic(), m.linear.x, m.angular.z)), 100)
    ex = SingleThreadedExecutor()
    ex.add_node(r.robot)
    ex.add_node(r.sniffer)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    r.node = RunnerNode()
    r.limits = Limits.from_params({'wheel_radius': 0.10, 'track_width': 0.535, 'gear_ratio': 15.0,
                                   'max_motor_rpm': 600.0, 'max_linear_vel': 0.5,
                                   'max_angular_vel': 1.0})
    r.cfg = ExecConfig(safety=SafetyConfig(time_limit=60.0), preflight_timeout=4.0, final_wait=1.0)
    yield r
    r.node.destroy_node()
    ex.shutdown()
    r.robot.destroy_node()
    r.sniffer.destroy_node()
    rclpy.shutdown()
    th.join(timeout=2)


def quiet(*_a: object, **_k: object) -> None:
    """Hicbir sey yazmayan log fonksiyonu."""
    pass


def after_start(delay: float, fn: Callable[[], None]) -> Callable[[str], None]:
    """Kosunun ilk parcasi basladiktan `delay` s sonra `fn` calistiran bir log fonksiyonu verir."""
    fired = []

    def log(_msg: str) -> None:
        """Ilk mesajda zamanlayiciyi kurar."""
        if not fired:
            fired.append(1)
            threading.Timer(delay, fn).start()
    return log


def test_driver_params_are_read(rig: Rig) -> None:
    """Surucu parametreleri servisle okunur."""
    p = rig.node.read_driver_params()
    assert p['wheel_radius'] == pytest.approx(0.10) and p['gear_ratio'] == pytest.approx(15.0)
    assert Limits.from_params(p).max_linear == pytest.approx(0.4189, abs=1e-3)


def test_straight_run_reaches_target_and_recovers_radii(rig: Rig) -> None:
    """Duz kosu hedefe varir ve gercek yaricaplar geri bulunur."""
    spec = scenarios.t3(distance=0.8, speed=0.30, repeat=1, which='forward')[0]
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert out.completed, out.abort_reason
    summary = runlog.clean(runlog.build_summary(out.rows, out.marks, True, None))
    assert summary['final_pose']['x'] == pytest.approx(0.8, abs=0.04)
    # what a person with a tape measure would read: the true distance each wheel rolled
    phys = {'d_left': rig.robot.true_dl, 'd_right': rig.robot.true_dr,
            'heading_deg': math.degrees(rig.robot.true_yaw), 'lateral_m': rig.robot.true_y}
    params = {'wheel_radius': 0.10, 'track_width': 0.535, 'gear_ratio': 15.0}
    meta = {'direction': 'forward', 'test': 'T3'}
    s = calibration.suggest('straight', meta, summary, phys, params)
    assert s['wheel_radius_left_m'] == pytest.approx(0.098, rel=2e-3)
    assert s['wheel_radius_right_m'] == pytest.approx(0.099, rel=2e-3)
    assert rig.cmds[-1][1:] == (0.0, 0.0)               # ends with a zero command
    assert {'t', 'x', 'rpm_ch1', 'cmd_v'} <= set(out.rows[0])
    assert any(float(r['rpm_ch1']) != 0 for r in out.rows)


def test_spin_run_recovers_true_track_width(rig: Rig) -> None:
    """Yerinde donus kosusu gercek iz genisligini geri bulur."""
    spec = scenarios.t4(rotations=0.5, rate=1.0, repeat=1, which='ccw')[0]
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert out.completed, out.abort_reason
    summary = runlog.clean(runlog.build_summary(out.rows, out.marks, True, None))
    # the braking margin assumes 0.1 s of latency; the fake is faster, so it stops a little early
    assert summary['final_pose']['yaw_unwrapped_rad'] == pytest.approx(math.pi, abs=0.12)
    real_deg = math.degrees(rig.robot.true_yaw)
    phys = {'full_turns': 0, 'residual_deg': real_deg}
    # equal radii in this check, so use the left radius for both
    params = {'wheel_radius': 0.10, 'track_width': 0.535, 'gear_ratio': 15.0}
    s = calibration.suggest('spin', {'direction': 'ccw', 'test': 'T4'}, summary, phys, params)
    true_effective = 0.55 * (0.10 / ((0.098 + 0.099) / 2))   # radii enter the rotation too
    assert s['track_width_suggested_m'] == pytest.approx(true_effective, rel=5e-3)


def test_square_corner_run_ends_on_heading(rig: Rig) -> None:
    """Kare kosusu beklenen yonde biter."""
    spec = RunSpec('T5', 'mini square', [
        Segment('side', v=0.3, stop_on='distance', target=0.5),
        Segment('corner', w=1.0, stop_on='yaw', target=math.pi / 2)], 'square', {}, extent=1.0)
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert out.completed, out.abort_reason
    fp = runlog.build_summary(out.rows, out.marks, True, None)['final_pose']
    assert fp['yaw_unwrapped_rad'] == pytest.approx(math.pi / 2, abs=0.12)
    assert fp['x'] == pytest.approx(0.5, abs=0.04)


def test_fault_flag_aborts_and_sends_zero(rig: Rig) -> None:
    """Hata bayragi kosuyu durdurur ve sifir komut gider."""
    spec = RunSpec('T3', 'long', [Segment('go', v=0.3, stop_on='distance', target=3.0)],
                   'straight', {}, extent=3.1)
    out = rig.node.execute(spec, rig.cfg, rig.limits,
                           log=after_start(
                               1.0, lambda: setattr(rig.robot, 'motor_flags', 'LoopError')))
    assert not out.completed and 'LoopError' in out.abort_reason
    assert rig.cmds[-1][1:] == (0.0, 0.0)
    time.sleep(0.5)
    assert rig.robot.cur_v == 0.0


def test_fault_flag_estop_state_aborts(rig: Rig) -> None:
    """Acil durdurma (EStop) durumu kosuyu durdurur."""
    spec = RunSpec('T3', 'long', [Segment('go', v=0.3, stop_on='distance', target=3.0)],
                   'straight', {}, extent=3.1)
    out = rig.node.execute(spec, rig.cfg, rig.limits,
                           log=after_start(
                               1.0, lambda: setattr(rig.robot, 'fault_flags', 'OverHeat')))
    assert not out.completed and ('OverHeat' in out.abort_reason or 'ERROR' in out.abort_reason)


def test_odom_loss_aborts(rig: Rig) -> None:
    """/wheel_odom kesilirse kosu durur."""
    spec = RunSpec('T3', 'long', [Segment('go', v=0.3, stop_on='distance', target=3.0)],
                   'straight', {}, extent=3.1)
    out = rig.node.execute(spec, rig.cfg, rig.limits,
                           log=after_start(1.0, lambda: setattr(rig.robot, 'drop_odom', True)))
    assert not out.completed and '/wheel_odom' in out.abort_reason
    assert rig.cmds[-1][1:] == (0.0, 0.0)


def test_no_motion_aborts(rig: Rig) -> None:
    """Komut varken arac donmusse kosu durur."""
    rig.robot.frozen = True
    rig.cfg.safety.no_motion_time = 1.0
    spec = RunSpec('T3', 'stuck', [Segment('go', v=0.3, stop_on='distance', target=1.0)],
                   'straight', {}, extent=1.1)
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert not out.completed and 'no motion' in out.abort_reason


def test_distance_limit_aborts(rig: Rig) -> None:
    """Mesafe siniri asilirsa kosu durur."""
    rig.cfg.safety.max_distance = 0.4
    spec = RunSpec('T3', 'overrun', [Segment('go', v=0.3, stop_on='distance', target=2.0)],
                   'straight', {}, extent=0.0)
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert not out.completed and 'from the start' in out.abort_reason
    assert rig.cmds[-1][1:] == (0.0, 0.0)


def test_segment_time_limit_aborts(rig: Rig) -> None:
    """Parca sure siniri asilirsa kosu durur."""
    segment = Segment('go', v=0.3, stop_on='distance', target=1.0, max_time=0.8)
    spec = RunSpec('T3', 'slow', [segment], 'straight', {}, extent=1.1)
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert not out.completed and 'did not finish' in out.abort_reason


def test_run_time_limit_aborts(rig: Rig) -> None:
    """Kosu sure siniri asilirsa kosu durur."""
    rig.cfg.safety.time_limit = 1.0
    spec = scenarios.t3(distance=1.0, speed=0.2, repeat=1, which='forward')[0]
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert not out.completed and 'time limit' in out.abort_reason


def test_ctrl_c_sends_zero(rig: Rig) -> None:
    """Ctrl+C durdurur ve sifir komut gonderir."""
    spec = RunSpec('T2', 'hold', [Segment('go', v=0.3, stop_on='time', duration=5.0)], 'none', {},
                   extent=2.0)
    # raise KeyboardInterrupt from inside the run loop, as SIGINT would
    original = rig.node.snapshot
    state = {'n': 0}

    def snap(t: float) -> Snapshot:
        """Varsayilan degerleri `kw` ile ezilmis bir Snapshot kurar."""
        state['n'] += 1
        if state['n'] == 30:
            raise KeyboardInterrupt
        return original(t)
    rig.node.snapshot = snap
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert not out.completed and out.abort_reason == 'Ctrl+C'
    assert rig.cmds[-1][1:] == (0.0, 0.0)


def test_refused_before_moving(rig: Rig) -> None:
    """Sinirlara uymayan kosu hareket baslamadan reddedilir."""
    with pytest.raises(CommandRefused):
        fast = RunSpec('T2', 'fast', [Segment('go', v=0.5, stop_on='time', duration=1.0)],
                       'none', {}, extent=1.0)
        rig.node.execute(fast, rig.cfg, rig.limits, log=quiet)
    with pytest.raises(CommandRefused):
        rig.node.execute(scenarios.t3(distance=6.0, repeat=1, which='forward')[0], rig.cfg,
                         rig.limits, log=quiet)
    assert not [c for c in rig.cmds if c[1] != 0.0]


def test_second_cmd_vel_publisher_is_refused(rig: Rig) -> None:
    """Ikinci bir cmd_vel yayincisi varsa kosu baslamaz."""
    other = Node('other_publisher')
    pub = other.create_publisher(Twist, 'cmd_vel', 10)
    try:
        time.sleep(0.5)
        spec = scenarios.t1(duration=1.0)[0]
        with pytest.raises(PreflightError, match='another node publishes'):
            rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    finally:
        other.destroy_publisher(pub)
        other.destroy_node()


def test_preflight_fails_without_driver(rig: Rig) -> None:
    """Surucu yoksa on kontrol hata verir."""
    rig.robot.drop_odom = True
    rig.robot.drop_diag = True
    rig.cfg.preflight_timeout = 1.0
    with pytest.raises(PreflightError):
        rig.node.execute(scenarios.t1(duration=1.0)[0], rig.cfg, rig.limits, log=quiet)


def test_t1_stationary_passes(rig: Rig) -> None:
    """T1 duragan kosusu temiz gecer."""
    spec = scenarios.t1(duration=2.0)[0]
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert out.completed
    summary = runlog.clean(runlog.build_summary(out.rows, out.marks, True, None))
    assert calibration.suggest('none', {'test': 'T1'}, summary, {}, {})['pass'] is True


def test_t2_speed_step_tracking(rig: Rig) -> None:
    """T2 hiz basamagi komut hizina yakin olculur."""
    spec = scenarios.t2(speeds=(0.3,), repeat=1, hold=4.0)[0]
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert out.completed, out.abort_reason
    summary = runlog.clean(runlog.build_summary(out.rows, out.marks, True, None))
    params = {'wheel_radius': 0.10, 'track_width': 0.535, 'gear_ratio': 15.0}
    s = calibration.suggest('none', dict(spec.meta, test='T2'), summary, {}, params)
    assert s['odom_v_mean_mps'] == pytest.approx(0.3, abs=0.01)
    assert abs(s['rpm_ch1_error_pct']) < 2.0


def test_t8_cut_measures_the_stop(rig: Rig) -> None:
    """T8 komut kesme testi durma mesafesini olcer."""
    spec = scenarios.t8('cut', speeds=(0.3,), drive_time=2.5, wait=2.0)[0]
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert out.completed, out.abort_reason
    summary = runlog.clean(runlog.build_summary(out.rows, out.marks, True, None))
    cut = next(s for s in summary['segments'] if 'odom_stop_distance_m' in s)
    assert cut['odom_stop_distance_m'] < 0.1      # the fake stops at the 0.25 s timeout
    assert cut['odom_speed_at_cut'] == pytest.approx(0.3, abs=0.02)
    assert not [r for r in out.rows if r['seg'] == 1 and r['cmd_published']]


def test_t8_estop_is_tolerated_and_cleared(rig: Rig) -> None:
    """T8 estop testi hatayi tolere eder ve sonunda temizler."""
    spec = scenarios.t8('estop', speeds=(0.3,), drive_time=2.0, wait=1.5)[0]
    out = rig.node.execute(spec, rig.cfg, rig.limits, log=quiet)
    assert out.completed, out.abort_reason
    flags = {r['fault_flags'] for r in out.rows}
    assert 'EStop' in flags                       # seen in diagnostics while stopped
    assert rig.robot.fault_flags == 'none'
    time.sleep(0.7)
    assert rig.robot.cur_v == 0.0                 # no spontaneous motion after clear_faults


def test_full_cli_session_writes_files(rig: Rig, tmp_path: Path) -> None:
    """Tam CLI oturumu CSV, JSON ve results.jsonl yazar."""
    args = cli.build_parser().parse_args(
        ['t3', '--distance', '0.6', '--speed', '0.3', '--repeat', '1', '--dir', 'forward',
         '--yes', '--log-dir', str(tmp_path), '--session', 's1'])
    answers = iter(['0,59', '0,595', '0,3', '0', ''])
    code = cli.run_session(cli.make_specs(args), args, rig.node,
                           input_fn=lambda _p: next(answers), say=quiet)
    assert code == 0
    d = tmp_path / 's1'
    assert (d / 'T3_1.csv').exists() and (d / 'T3_1.json').exists()
    rec = json.loads((d / 'T3_1.json').read_text())
    assert rec['physical']['d_left'] == 0.59
    assert rec['suggestion']['wheel_radius_left_m'] == pytest.approx(
        0.59 / rec['summary']['wheel_angle_left_rad'])
    lines = (d / 'results.jsonl').read_text().splitlines()
    assert len(lines) == 1 and json.loads(lines[0])['name'] == 'T3_1'
    # a second run gets the next number; measure re-enters the physical values
    code = cli.run_session(cli.make_specs(args), args, rig.node, say=quiet,
                           input_fn=lambda _p: '')
    assert code == 0 and (d / 'T3_2.json').exists()
    args2 = cli.build_parser().parse_args(['measure', 'T3_2', '--log-dir', str(tmp_path),
                                           '--session', 's1'])
    answers = iter(['0,58', '0,58', '', '', ''])
    assert cli.cmd_measure(args2, input_fn=lambda _p: next(answers), say=quiet) == 0
    rows = [json.loads(x) for x in (d / 'results.jsonl').read_text().splitlines()]
    assert len(rows) == 2 and rows[-1]['physical']['d_left'] == 0.58
    args3 = cli.build_parser().parse_args(
        ['summary', '--log-dir', str(tmp_path), '--session', 's1'])
    lines = []
    assert cli.cmd_summary(args3, say=lines.append) == 0 and 'T3_1' in lines[0]


def test_cli_from_skips_the_first_runs(rig: Rig, tmp_path: Path) -> None:
    """--from 2 planin ilk kosusunu atlar; gecersiz numara hic surmeden doner."""
    base = ['t3', '--distance', '0.6', '--speed', '0.3', '--repeat', '1', '--dir', 'both',
            '--yes', '--no-prompt', '--log-dir', str(tmp_path), '--session', 's3']
    args = cli.build_parser().parse_args(base + ['--from', '2'])
    assert cli.run_session(cli.make_specs(args), args, rig.node, say=quiet) == 0
    d = tmp_path / 's3'
    rec = json.loads((d / 'T3_1.json').read_text())
    assert rec['meta']['direction'] == 'backward' and not (d / 'T3_2.json').exists()
    bad = cli.build_parser().parse_args(base + ['--from', '9'])
    assert cli.run_session(cli.make_specs(bad), bad, rig.node, say=quiet) == 2
    assert not (d / 'T3_2.json').exists()


def test_cli_stops_the_session_after_an_abort(rig: Rig, tmp_path: Path) -> None:
    """Bir kosu durdurulursa CLI kalan kosulari iptal eder."""
    args = cli.build_parser().parse_args(
        ['t3', '--distance', '2.0', '--speed', '0.3', '--repeat', '2', '--dir', 'forward',
         '--yes', '--no-prompt', '--log-dir', str(tmp_path), '--session', 's2'])
    code = cli.run_session(cli.make_specs(args), args, rig.node,
                           say=after_start(
                               1.0, lambda: setattr(rig.robot, 'motor_flags', 'Stall')))
    assert code == 3
    d = tmp_path / 's2'
    assert (d / 'T3_1.json').exists() and not (d / 'T3_2.json').exists()
    assert json.loads((d / 'T3_1.json').read_text())['summary']['completed'] is False
