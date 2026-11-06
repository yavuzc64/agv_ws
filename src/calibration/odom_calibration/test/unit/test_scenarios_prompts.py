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

"""Senaryolar, olcum formlari, oneriler ve kayit/rapor birim testleri (ROS yok)."""

import math
from pathlib import Path
from typing import List, Optional

from odom_calibration import calibration, cli, prompts, report, runlog, scenarios
import pytest


def test_prompt_parsing() -> None:
    """Cevaplar sayiya cevrilir; virgul kabul edilir, bos cevap None olur."""
    assert prompts.parse_value('0,52', 'float') == 0.52
    assert prompts.parse_value('  ', 'float') is None
    assert prompts.parse_value('3', 'int') == 3
    assert prompts.parse_value('hafif', 'text') == 'hafif'
    with pytest.raises(ValueError):
        prompts.parse_value('abc', 'float')


def test_ask_form_reasks_on_bad_input() -> None:
    """Gecersiz cevapta ayni alan yeniden sorulur."""
    answers = iter(['x', '3,95', '', '', '', ''])
    out = prompts.ask_form('straight', lambda _p: next(answers), lambda *_a: None)
    assert out['d_left'] == 3.95 and out['d_right'] is None and out['note'] is None


def test_every_scenario_builds_and_forms_exist() -> None:
    """Her senaryo kurulur ve olcum formlari tanimlidir."""
    runs = (scenarios.t1() + scenarios.t2() + scenarios.t3() + scenarios.t4() + scenarios.t5() +
            scenarios.t6() + scenarios.t7() + scenarios.t8('cut') + scenarios.t8('estop') +
            scenarios.t8('manual'))
    assert {r.test for r in runs} == {f'T{i}' for i in range(1, 9)}
    for r in runs:
        assert r.measure in prompts.FORMS or r.measure == prompts.PEN_FORM
        assert r.segments and scenarios.estimate_duration(r) > 0


def test_default_counts_match_ground_tests_doc() -> None:
    """Varsayilan kosu sayilari GROUND_TESTS.md ile uyumludur."""
    assert len(scenarios.t3()) == 6                 # 3 forward + 3 backward
    assert len(scenarios.t4()) == 6
    assert len(scenarios.t5()) == 10                # 5 laps per direction
    assert [r.meta['direction'] for r in scenarios.t3(repeat=2)] == [
        'forward', 'backward', 'forward', 'backward']
    assert len(scenarios.t3(which='forward', repeat=3)) == 3
    assert len(scenarios.t2()) == 8                 # 4 speeds x 2


def test_extents_fit_the_default_limit() -> None:
    """Varsayilan kosularin menzili varsayilan mesafe sinirina sigar."""
    for r in scenarios.t3() + scenarios.t4() + scenarios.t5() + scenarios.t6() + scenarios.t7():
        assert r.extent <= 4.5, r.label


def test_square_has_four_sides_and_turns() -> None:
    """Kare yol dort kenar ve dort kose icerir."""
    r = scenarios.t5(repeat=1, which='ccw')[0]
    kinds = [s.stop_on for s in r.segments]
    assert kinds == ['distance', 'yaw'] * 4
    assert all(s.w > 0 for s in r.segments if s.stop_on == 'yaw')
    cw = scenarios.t5(repeat=1, which='cw')[0]
    assert all(s.w < 0 for s in cw.segments if s.stop_on == 'yaw')


def test_t8_estop_ends_with_clear_faults_and_is_tolerant() -> None:
    """T8 estop kosusu clear_faults ile biter ve toleranslidir."""
    r = scenarios.t8('estop', speeds=(0.2,))[0]
    assert [s.action for s in r.segments] == [None, 'estop', 'clear_faults']
    assert all(s.tolerant for s in r.segments[1:]) and not r.segments[0].tolerant
    assert r.segments[1].silent


def straight_summary(dl: float, dr: float, x: Optional[float] = None) -> dict:
    """Verilen tekerlek aci degisimlerine uygun sahte bir kosu ozeti kurar."""
    return {'final_pose': {'x': x if x is not None else 0.1 * (dl + dr) / 2, 'y': 0.0,
                           'yaw_rad': 0.0, 'yaw_unwrapped_rad': 0.0},
            'wheel_angle_left_rad': dl, 'wheel_angle_right_rad': dr}


PARAMS = {'wheel_radius': 0.10, 'track_width': 0.535, 'gear_ratio': 15.0}


def test_straight_suggestion_recovers_radii() -> None:
    """Duz kosu onerisi gercek tekerlek yaricaplarini geri bulur."""
    summary = straight_summary(40.0, 40.0)
    phys = {'d_left': 3.92, 'd_right': 3.96, 'heading_deg': math.degrees((3.96 - 3.92) / 0.535),
            'lateral_m': 0.01}
    meta = {'direction': 'forward', 'test': 'T3'}
    s = calibration.suggest('straight', meta, summary, phys, PARAMS)
    assert s['wheel_radius_left_m'] == pytest.approx(0.098)
    assert s['wheel_radius_right_m'] == pytest.approx(0.099)
    assert s['wheel_radius_mean_m'] == pytest.approx(0.0985)
    assert s['wheel_radius_scaled_m'] == pytest.approx(0.0985)
    assert s['radius_ratio_right_over_left'] == pytest.approx(0.099 / 0.098)
    assert s['distance_error_pct'] == pytest.approx((4.0 - 3.94) / 3.94 * 100)
    # heading-based cross check agrees with the per-wheel measurement
    assert s['wheel_radius_left_from_heading_m'] == pytest.approx(0.098)
    assert s['pose_error']['dx_m'] == pytest.approx(4.0 - 3.94)


def test_straight_backward_uses_magnitudes() -> None:
    """Geri kosuda oneri buyuklukleri kullanir."""
    summary = straight_summary(-40.0, -40.0, x=-4.0)
    phys = {'d_left': 3.92, 'd_right': 3.92, 'heading_deg': 0.0}
    meta = {'direction': 'backward', 'test': 'T3'}
    s = calibration.suggest('straight', meta, summary, phys, PARAMS)
    assert s['wheel_radius_left_m'] == pytest.approx(0.098)
    assert s['measured_distance_m'] == pytest.approx(-3.92)
    assert s['pose_error']['dx_m'] == pytest.approx(-4.0 + 3.92)


def test_straight_without_measurements_gives_odom_only() -> None:
    """Olcum yoksa oneri yalnizca odometri degerlerini icerir."""
    s = calibration.suggest('straight', {'direction': 'forward', 'test': 'T3'},
                            straight_summary(40.0, 40.0), {}, PARAMS)
    assert 'wheel_radius_left_m' not in s and s['odom_distance_m'] == pytest.approx(4.0)


def test_spin_suggestion() -> None:
    """Donus onerisi iz genisligini odom ve gercek donustan hesaplar."""
    summary = {'final_pose': {'x': 0, 'y': 0, 'yaw_rad': 0.0,
                              'yaw_unwrapped_rad': 4 * math.pi * 1.03},
               'wheel_angle_left_rad': -1.0, 'wheel_angle_right_rad': 1.0}
    s = calibration.suggest('spin', {'test': 'T4', 'direction': 'ccw'}, summary,
                            {'full_turns': 2, 'residual_deg': 0.0, 'center_shift_m': 0.04}, PARAMS)
    assert s['track_width_suggested_m'] == pytest.approx(0.535 * 1.03)
    assert s['rotation_error_pct'] == pytest.approx(3.0)
    assert s['center_shift_m'] == 0.04


def test_closure_has_no_umbmark_numbers() -> None:
    """Kapanis onerisi UMBmark sayisi icermez."""
    summary = {'final_pose': {'x': 0.05, 'y': -0.02, 'yaw_rad': 0.01, 'yaw_unwrapped_rad': 0.01}}
    s = calibration.suggest('square', {'test': 'T5', 'laps': 1}, summary,
                            {'x_m': 0.0, 'y_m': 0.0, 'heading_deg': 0.0}, PARAMS)
    assert s['pose_error']['dx_m'] == pytest.approx(0.05)
    assert 'umbmark' in s and 'not computed' in s['umbmark']
    assert not any('umbmark' in k and isinstance(v, float) for k, v in s.items())


def rows_still(n: int = 100, drift: float = 0.0) -> List[dict]:
    """Duran bir aracin n satirlik sahte kaydini kurar (istege bagli kayma ile)."""
    return [{'t': i * 0.02, 'seg': 0, 'phase': 'move', 'x': drift * i / n, 'y': 0.0, 'yaw': 0.0,
             'odom_v': 0.0, 'odom_w': 0.0, 'motor_flags_ch1': 'none', 'motor_flags_ch2': 'none',
             'fault_flags': 'none', 'count_rate_hz': 100.0, 'bad_lines': 0, 'nacks': 0,
             'odom_glitches': 0, 'battery_v': 27.8} for i in range(n)]


def test_t1_pass_and_fail() -> None:
    """T1 kontrolu temiz kayitta gecer, kayan kayitta kalir."""
    marks = [{'name': 's', 'index': 0, 't_start': 0.0, 't_end': 2.0}]
    ok = runlog.build_summary(rows_still(), marks, True, None)
    assert calibration.suggest('none', {'test': 'T1'}, ok, {}, PARAMS)['pass'] is True
    bad = runlog.build_summary(rows_still(drift=0.01), marks, True, None)
    assert calibration.suggest('none', {'test': 'T1'}, bad, {}, PARAMS)['pass'] is False


def test_run_naming_and_csv_roundtrip(tmp_path: Path) -> None:
    """Kosu adlari artar ve CSV yazip okuma veriyi korur."""
    d = str(tmp_path)
    assert runlog.next_run_name(d, 'T3') == 'T3_1'
    runlog.write_csv(str(tmp_path / 'T3_1.csv'), rows_still(3))
    assert runlog.next_run_name(d, 'T3') == 'T3_2'
    assert runlog.next_run_name(d, 'T4') == 'T4_1'
    back = runlog.read_csv(str(tmp_path / 'T3_1.csv'))
    assert len(back) == 3 and set(runlog.COLUMNS) == set(back[0])
    assert float(back[0]['battery_v']) == 27.8


def test_summary_text_report() -> None:
    """Ozet raporu test koduna gore gruplanmis metin uretir."""
    rec = {'name': 'T3_1', 'test': 'T3', 'meta': {'direction': 'forward', 'speed': 0.2},
           'suggestion': {'wheel_radius_left_m': 0.098, 'wheel_radius_right_m': 0.099,
                          'wheel_radius_mean_m': 0.0985, 'radius_ratio_right_over_left': 1.01,
                          'distance_error_pct': 1.5}}
    text = report.format_records([rec, dict(rec, name='T3_2')])
    assert 'T3_1' in text and 'r_sol' in text and 'n=2' in text and 'teyit' in text


def test_summary_marks_stopped_runs_and_leaves_them_out_of_averages() -> None:
    """Durdurulmus kosu nedeniyle gosterilir ama ortalamaya girmez."""
    rec = {'name': 'T3_1', 'test': 'T3', 'meta': {'direction': 'forward', 'speed': 0.2},
           'summary': {'completed': True},
           'suggestion': {'wheel_radius_left_m': 0.098, 'wheel_radius_right_m': 0.099,
                          'wheel_radius_mean_m': 0.0985, 'radius_ratio_right_over_left': 1.01}}
    stopped = dict(rec, name='T3_2', summary={'completed': False, 'abort_reason': 'Ctrl+C'},
                   suggestion={'wheel_radius_left_m': 0.2})
    text = report.format_records([rec, stopped])
    assert '2 kosu (1 durdurulmus' in text
    assert 'T3_2: DURDURULDU - Ctrl+C' in text
    assert 'n=1' in text and '0.20000' not in text


def test_from_option_defaults_to_the_first_run_and_is_validated() -> None:
    """--from varsayilan 1'dir; plan disindaki numara hata verir."""
    parser = cli.build_parser()
    assert parser.parse_args(['t3']).start_from == 1
    args = parser.parse_args(['t3', '--from', '4'])
    assert cli.resolve_start(args, 6) == 4
    for bad in (0, 7):
        with pytest.raises(ValueError):
            cli.resolve_start(parser.parse_args(['t3', '--from', str(bad)]), 6)
