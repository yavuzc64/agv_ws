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

"""Saglik olcutlerinin bilinen sentetik verilerde dogrulugu."""

from datetime import date
import math
from pathlib import Path

import numpy as np
import pytest
from slam_demo import metrics as calc
from slam_demo import monitor, report
from slam_demo.metrics import PoseSeries
from slam_demo.session import next_session_dir, resolve_session


def _line(length_m: float, count: int = 500) -> PoseSeries:
    """X ekseninde duz bir yorunge uretir."""
    time_s = np.linspace(0.0, 10.0, count)
    return PoseSeries(
        time_s, np.linspace(0.0, length_m, count), np.zeros(count), np.zeros(count))


def test_rate_stats_finds_rate_and_gap() -> None:
    """10 Hz dizide tek bosluk en buyuk aralik olarak gorunur."""
    times = np.concatenate([np.arange(0, 10, 0.1), np.arange(11, 12, 0.1)])
    stats = calc.rate_stats(times)
    assert stats.median_gap_s == pytest.approx(0.1)
    assert stats.max_gap_s == pytest.approx(1.1, abs=1e-6)
    assert calc.count_gaps(times, 0.1) == 1


def test_rate_stats_needs_two_messages() -> None:
    """Tek mesajla istatistik uretilmez."""
    assert calc.rate_stats(np.array([1.0])) is None


def test_compose_applies_rotation_and_translation() -> None:
    """Map -> odom 90 derece ve 1 m oteleme, odom pozunu dogru tasir."""
    map_odom = PoseSeries(
        np.array([0.0]), np.array([1.0]), np.array([0.0]), np.array([math.pi / 2]))
    odom = PoseSeries(np.array([1.0]), np.array([2.0]), np.array([0.0]), np.array([0.0]))
    composed = calc.compose_poses(map_odom, odom)
    assert composed.x_m[0] == pytest.approx(1.0)
    assert composed.y_m[0] == pytest.approx(2.0)
    assert composed.yaw_rad[0] == pytest.approx(math.pi / 2)


def test_compose_drops_samples_before_first_correction() -> None:
    """Ilk map -> odom'dan onceki odometri ornekleri atilir."""
    map_odom = PoseSeries(np.array([5.0]), np.zeros(1), np.zeros(1), np.zeros(1))
    assert len(calc.compose_poses(map_odom, _line(1.0))) == 250


def test_relative_to_start_removes_initial_pose() -> None:
    """Baslangicta yaw 90 derece iken +y hareketi baslangic cercevesinde +x olur."""
    series = PoseSeries(
        np.array([0.0, 1.0]), np.array([1.0, 1.0]), np.array([1.0, 3.0]),
        np.array([math.pi / 2, math.pi / 2]))
    relative = calc.relative_to_start(series)
    assert relative.x_m[1] == pytest.approx(2.0)
    assert relative.y_m[1] == pytest.approx(0.0)
    assert relative.yaw_rad[1] == pytest.approx(0.0)


def test_path_ignores_jitter() -> None:
    """Esik altindaki titresim yola eklenmez."""
    count = 200
    jitter = PoseSeries(
        np.arange(count, dtype=float), 0.01 * (-1.0) ** np.arange(count),
        np.zeros(count), np.zeros(count))
    assert calc.cumulative_path_m(jitter)[-1] == 0.0
    assert calc.cumulative_path_m(_line(4.0))[-1] == pytest.approx(4.0, abs=0.06)


def test_total_yaw_counts_both_directions_across_wrap() -> None:
    """Iki yonde birer tam tur 720 derece sayilir, sarmalama bozmaz."""
    angles = np.concatenate([np.linspace(0, 2 * np.pi, 400), np.linspace(2 * np.pi, 0, 400)])
    wrapped = np.arctan2(np.sin(angles), np.cos(angles))
    series = PoseSeries(np.arange(800.0), np.zeros(800), np.zeros(800), wrapped)
    assert math.degrees(calc.total_yaw_rad(series)) == pytest.approx(720.0, abs=3.0)


def test_ratio_error_recovers_known_scale() -> None:
    """Yuzde 2 olcek hatasi bulunur; kisa olcum degerlendirilmez."""
    assert calc.ratio_error_pct(4.08, 4.0, 1.0) == pytest.approx(2.0)
    assert calc.ratio_error_pct(0.5, 0.4, 1.0) is None


def test_find_jumps_counts_only_large_steps() -> None:
    """Kucuk duzeltme sayilmaz, 10 cm'lik sicrama sayilir."""
    x_m = np.concatenate([np.linspace(0.0, 0.01, 50), np.full(50, 0.11)])
    series = PoseSeries(np.arange(100.0), x_m, np.zeros(100), np.zeros(100))
    count, largest_m, _ = calc.find_jumps(series)
    assert count == 1
    assert largest_m == pytest.approx(0.1, abs=1e-3)


def test_stationary_jitter_measures_peak_to_peak() -> None:
    """Tepe-tepe konum ve yaw degisimi olculur."""
    series = PoseSeries(
        np.arange(3.0), np.array([0.0, 0.03, 0.0]), np.zeros(3), np.array([0.0, 0.01, 0.0]))
    extent_m, yaw_rad = calc.stationary_jitter(series)
    assert extent_m == pytest.approx(0.03)
    assert yaw_rad == pytest.approx(0.01)


def test_worst_drift_needs_minimum_path() -> None:
    """Yuzde 2 olcek hatasi 2 cm/m verir; kisa yolda sonuc yoktur."""
    worst = calc.worst_drift_per_m(_line(4.08), _line(4.0))
    assert worst[0] == pytest.approx(0.02, abs=2e-3)
    assert calc.worst_drift_per_m(_line(0.5), _line(0.5)) is None


def test_return_error_wraps_yaw() -> None:
    """Yaw farki -180, 180 araligina sarilir."""
    distance_m, yaw_rad = calc.return_error(
        (0.03, 0.04, math.radians(179.0)), (0.0, 0.0, math.radians(-179.0)))
    assert distance_m == pytest.approx(0.05)
    assert math.degrees(yaw_rad) == pytest.approx(2.0)


def test_wall_errors_report_worst_pair() -> None:
    """En kotu cift yuzde ve metre olarak raporlanir."""
    percent, meters = calc.wall_errors([(5.0, 5.05), (2.0, 2.04)])
    assert percent == pytest.approx(2.0)
    assert meters == pytest.approx(0.05)
    assert calc.wall_errors([]) is None


@pytest.mark.parametrize('value,expected', [
    (None, 'OLCUM YOK'), (1.0, 'YESIL'), (2.0, 'YESIL'), (3.0, 'SARI'), (6.0, 'KIRMIZI')])
def test_grade_boundaries(value: float, expected: str) -> None:
    """Esik degeri alt dereceye dahildir."""
    assert calc.grade(value, 2.0, 5.0) == expected


def test_overall_grade_is_worst_measured() -> None:
    """Olcum yok satirlari genel dereceyi bozmaz, en kotu olcum belirler."""
    assert report.overall_grade([{'grade': 'YESIL'}, {'grade': 'OLCUM YOK'}]) == 'YESIL'
    assert report.overall_grade([{'grade': 'YESIL'}, {'grade': 'KIRMIZI'}]) == 'KIRMIZI'
    assert report.overall_grade([{'grade': 'OLCUM YOK'}]) == 'OLCUM YOK'


def test_session_numbers_are_unique(tmp_path: Path) -> None:
    """Var olan oturum atlanir; ad en son oturuma cozulur."""
    first = next_session_dir(tmp_path, 'S3', date(2026, 11, 4))
    assert first.name == '2026-11-04_S3_1'
    first.mkdir()
    second = next_session_dir(tmp_path, 'S3', date(2026, 11, 4))
    assert second.name == '2026-11-04_S3_2'
    assert resolve_session(tmp_path, 'S3') == first
    with pytest.raises(FileNotFoundError):
        resolve_session(tmp_path, 'S9')


def test_resource_summary_finds_memory_growth() -> None:
    """Dakikada 10 MB artis bulunur; eksik dugum satirlari atlanir."""
    rows = [{'time_s': float(i), 'cpu_total_pct': 50.0, 'mem_total_pct': 40.0,
             'async_slam_toolbox_node_rss_mb': 100.0 + i * 10.0 / 60.0} for i in range(120)]
    rows[0]['async_slam_toolbox_node_rss_mb'] = float('nan')
    summary = monitor.summarize(rows)
    assert summary['slam_rss_growth_mb_per_min'] == pytest.approx(10.0)
    assert summary['cpu_total_p95_pct'] == pytest.approx(50.0)
    assert monitor.summarize([]) == {
        'cpu_total_p95_pct': None, 'mem_total_max_pct': None,
        'slam_rss_growth_mb_per_min': None}
