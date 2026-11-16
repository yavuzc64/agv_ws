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

"""Oturumdan karne, metrics.json ve grafikler uretir."""

import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import matplotlib
import numpy as np
import yaml

from . import metrics as calc
from . import monitor
from .bag_reader import BagData, read_bag

matplotlib.use('Agg')
from matplotlib import pyplot  # noqa: E402, I100, I202

SURFACE = '#fcfcfb'
TEXT = '#0b0b0b'
MUTED = '#52514e'
GRID = '#e4e3df'
SLAM_COLOR = '#2a78d6'
ODOM_COLOR = '#eb6834'
GRADE_ORDER = ('KIRMIZI', 'SARI', 'YESIL')
SELF_HIT_FRACTION = 0.9
"""Taramalarin bu oranda yakin okuma veren isin govde yansimasi sayilir."""
STATIONARY_PATH_M = 0.05
"""Odometri yolu bundan kisaysa robot duruyor sayilir [m]."""
STATIONARY_YAW_RAD = math.radians(2.0)
"""Odometri donusu bundan kisaysa robot duruyor sayilir [rad]."""
MIN_PATH_FOR_RATIO_M = 1.0
"""Yol orani icin en az yol [m]."""
MIN_YAW_FOR_RATIO_RAD = 2.0 * math.pi * 0.9
"""Donus orani icin en az donus [rad]; yaklasik bir tam tur."""

Metrics = Dict[str, Optional[float]]


def _sensor_metrics(data: BagData) -> Metrics:
    """Sensor, ag ve TF hizi olcutlerini hesaplar.

    Args:
        data: Bag verisi.

    Returns:
        Olcut sozlugu; olculemeyen deger None.
    """
    result: Metrics = dict.fromkeys(
        ('scan_rate_error_pct', 'scan_age_p95_ms', 'scan_gaps_count', 'wheel_gap_ratio',
         'tf_rate_error_pct'))
    scan = calc.rate_stats(data.scan_recv_s)
    if scan:
        period_s = data.scan_time_s if data.scan_time_s > 0 else scan.median_gap_s
        if data.scan_time_s > 0:
            result['scan_rate_error_pct'] = abs(scan.mean_hz * data.scan_time_s - 1.0) * 100.0
        age_s = data.scan_recv_s - data.scan_stamp_s
        result['scan_age_p95_ms'] = float(np.percentile(age_s, 95)) * 1000.0
        result['scan_gaps_count'] = calc.count_gaps(data.scan_recv_s, period_s)
    wheel = calc.rate_stats(data.wheel_recv_s)
    if wheel and wheel.median_gap_s > 0:
        result['wheel_gap_ratio'] = wheel.p99_gap_s / wheel.median_gap_s
    odom_tf = calc.rate_stats(data.odom_base.time_s)
    if wheel and odom_tf and wheel.mean_hz > 0:
        result['tf_rate_error_pct'] = abs(odom_tf.mean_hz / wheel.mean_hz - 1.0) * 100.0
    return result


def _motion_metrics(data: BagData) -> Tuple[Metrics, Dict[str, float]]:
    """Odometri ve SLAM karsilastirma olcutlerini hesaplar.

    Args:
        data: Bag verisi.

    Returns:
        Karne olcutleri ve bilgi amacli toplamlar.
    """
    result: Metrics = dict.fromkeys(
        ('stationary_jitter_cm', 'stationary_jitter_deg', 'yaw_ratio_error_pct',
         'path_ratio_error_pct', 'drift_cm_per_m', 'drift_deg_per_m', 'pose_jumps_count'))
    info: Dict[str, float] = {}
    slam = calc.compose_poses(data.map_odom, data.odom_base)
    if len(slam) == 0:
        return result, info
    keep = data.odom_base.time_s >= slam.time_s[0]
    odom = calc.PoseSeries(
        data.odom_base.time_s[keep], data.odom_base.x_m[keep], data.odom_base.y_m[keep],
        data.odom_base.yaw_rad[keep])
    odom_path = float(calc.cumulative_path_m(odom)[-1])
    slam_path = float(calc.cumulative_path_m(slam)[-1])
    odom_yaw = calc.total_yaw_rad(odom)
    slam_yaw = calc.total_yaw_rad(slam)
    if odom_path < STATIONARY_PATH_M and odom_yaw < STATIONARY_YAW_RAD:
        extent_m, yaw_rad = calc.stationary_jitter(slam)
        result['stationary_jitter_cm'] = extent_m * 100.0
        result['stationary_jitter_deg'] = math.degrees(yaw_rad)
    result['path_ratio_error_pct'] = calc.ratio_error_pct(
        odom_path, slam_path, MIN_PATH_FOR_RATIO_M)
    result['yaw_ratio_error_pct'] = calc.ratio_error_pct(
        odom_yaw, slam_yaw, MIN_YAW_FOR_RATIO_RAD)
    drift = calc.worst_drift_per_m(calc.relative_to_start(odom), calc.relative_to_start(slam))
    if drift:
        result['drift_cm_per_m'] = drift[0] * 100.0
        result['drift_deg_per_m'] = math.degrees(drift[1])
    jumps, jump_m, jump_rad = calc.find_jumps(data.map_odom)
    result['pose_jumps_count'] = jumps
    info = {
        'odom_path_m': odom_path, 'slam_path_m': slam_path,
        'odom_yaw_deg': math.degrees(odom_yaw), 'slam_yaw_deg': math.degrees(slam_yaw),
        'largest_jump_cm': jump_m * 100.0, 'largest_jump_deg': math.degrees(jump_rad),
    }
    return result, info


def _reference_metrics(data: BagData, session_dir: Path) -> Metrics:
    """Yerdeki isaret ve lazer metre karsilastirmalarini hesaplar.

    Args:
        data: Bag verisi.
        session_dir: Oturum klasoru (marks.json, walls.json).

    Returns:
        Olcut sozlugu; referans girilmediyse None degerler.
    """
    result: Metrics = dict.fromkeys(
        ('return_error_cm', 'return_error_deg', 'wall_error_pct', 'wall_error_cm'))
    slam = calc.compose_poses(data.map_odom, data.odom_base)
    marks_path = session_dir / 'marks.json'
    if marks_path.exists() and len(slam) > 0:
        marks = json.loads(marks_path.read_text())
        relative = calc.relative_to_start(slam)
        distance_m, yaw_rad = calc.return_error(
            (relative.x_m[-1], relative.y_m[-1], relative.yaw_rad[-1]),
            (marks['x_m'], marks['y_m'], math.radians(marks['heading_deg'])))
        result['return_error_cm'] = distance_m * 100.0
        result['return_error_deg'] = math.degrees(yaw_rad)
    walls_path = session_dir / 'walls.json'
    if walls_path.exists():
        pairs = [tuple(item) for item in json.loads(walls_path.read_text())['pairs']]
        errors = calc.wall_errors(pairs)
        if errors:
            result['wall_error_pct'] = errors[0]
            result['wall_error_cm'] = errors[1] * 100.0
    return result


def scorecard(values: Metrics, thresholds: Dict[str, dict]) -> List[dict]:
    """Olcutleri esiklere gore karne satirlarina cevirir.

    Args:
        values: Olcut sozlugu.
        thresholds: thresholds.yaml icerigi.

    Returns:
        Esik dosyasindaki sirayla karne satirlari.
    """
    rows = []
    for key, limit in thresholds.items():
        value = values.get(key)
        rows.append({
            'key': key, 'label': limit['label'], 'unit': limit['unit'], 'value': value,
            'grade': calc.grade(value, limit['green'], limit['yellow']),
            'green': limit['green'],
        })
    return rows


def overall_grade(rows: List[dict]) -> str:
    """Karnenin en kotu derecesini verir.

    Args:
        rows: Karne satirlari.

    Returns:
        En kotu derece; hicbir olcum yoksa OLCUM YOK.
    """
    seen = {row['grade'] for row in rows}
    for level in GRADE_ORDER:
        if level in seen:
            return level
    return 'OLCUM YOK'


def _style_axes(axes: pyplot.Axes, title: str, xlabel: str, ylabel: str) -> None:
    """Eksenleri ortak sade stille bicimlendirir.

    Args:
        axes: Cizim ekseni.
        title: Baslik.
        xlabel: x ekseni adi.
        ylabel: y ekseni adi.
    """
    axes.set_facecolor(SURFACE)
    axes.set_title(title, color=TEXT, loc='left', fontsize=12)
    axes.set_xlabel(xlabel, color=MUTED)
    axes.set_ylabel(ylabel, color=MUTED)
    axes.tick_params(colors=MUTED, length=0)
    axes.grid(True, color=GRID, linewidth=0.8)
    axes.set_axisbelow(True)
    for side in ('top', 'right', 'left', 'bottom'):
        axes.spines[side].set_visible(False)


def _save_figure(figure: pyplot.Figure, path: Path) -> None:
    """Sekli PNG yazip bellegi birakir.

    Args:
        figure: Sekil.
        path: Hedef dosya.
    """
    figure.tight_layout()
    figure.savefig(path, dpi=150, facecolor=SURFACE)
    pyplot.close(figure)


def _plot_motion(data: BagData, plots: Path) -> None:
    """Yorunge ve odom-SLAM farki grafiklerini cizer.

    Args:
        data: Bag verisi.
        plots: Grafik klasoru.
    """
    slam = calc.compose_poses(data.map_odom, data.odom_base)
    if len(slam) == 0:
        return
    keep = data.odom_base.time_s >= slam.time_s[0]
    odom = calc.relative_to_start(calc.PoseSeries(
        data.odom_base.time_s[keep], data.odom_base.x_m[keep], data.odom_base.y_m[keep],
        data.odom_base.yaw_rad[keep]))
    slam = calc.relative_to_start(slam)
    figure, axes = pyplot.subplots(figsize=(7, 6), facecolor=SURFACE)
    axes.plot(slam.x_m, slam.y_m, color=SLAM_COLOR, linewidth=1.6, label='SLAM (map)')
    axes.plot(odom.x_m, odom.y_m, color=ODOM_COLOR, linewidth=1.6, label='Odometri (odom)')
    axes.set_aspect('equal', adjustable='datalim')
    _style_axes(axes, 'Yorunge, baslangic cercevesinde', 'x [m]', 'y [m]')
    axes.legend(frameon=False, labelcolor=MUTED)
    _save_figure(figure, plots / 'trajectory.png')
    figure, axes = pyplot.subplots(figsize=(8, 3.2), facecolor=SURFACE)
    difference_cm = np.hypot(odom.x_m - slam.x_m, odom.y_m - slam.y_m) * 100.0
    axes.plot(slam.time_s - slam.time_s[0], difference_cm, color=SLAM_COLOR, linewidth=1.6)
    _style_axes(axes, 'Odometri ile SLAM konum farki', 'sure [s]', 'fark [cm]')
    _save_figure(figure, plots / 'odom_slam_difference.png')


def save_plots(data: BagData, rows: List[Dict[str, float]], plots: Path) -> None:
    """Oturum grafiklerini yazar.

    Args:
        data: Bag verisi.
        rows: Kaynak CSV satirlari.
        plots: Grafik klasoru.
    """
    plots.mkdir(parents=True, exist_ok=True)
    _plot_motion(data, plots)
    if data.scan_recv_s.size > 1:
        figure, axes = pyplot.subplots(figsize=(8, 3.2), facecolor=SURFACE)
        times_s = data.scan_recv_s[1:] - data.scan_recv_s[0]
        axes.plot(times_s, np.diff(data.scan_recv_s) * 1000.0, color=SLAM_COLOR, linewidth=1.0)
        _style_axes(axes, '/scan mesaj araligi', 'sure [s]', 'aralik [ms]')
        _save_figure(figure, plots / 'scan_gaps.png')
    if len(rows) > 1:
        figure, axes = pyplot.subplots(figsize=(8, 3.2), facecolor=SURFACE)
        times_s = np.array([row['time_s'] for row in rows]) - rows[0]['time_s']
        axes.plot(times_s, [row['cpu_total_pct'] for row in rows], color=SLAM_COLOR, linewidth=1.6)
        _style_axes(axes, 'Toplam CPU', 'sure [s]', 'CPU [%]')
        axes.set_ylim(0, 100)
        _save_figure(figure, plots / 'cpu.png')


def _format_value(value: Optional[float]) -> str:
    """Karne degerini metne cevirir.

    Args:
        value: Olcum.

    Returns:
        Iki ondalikli metin; olcum yoksa tire.
    """
    return '-' if value is None else f'{value:.2f}'


def render_markdown(name: str, overall: str, rows: List[dict], info: dict) -> str:
    """Karneyi Markdown metnine cevirir.

    Args:
        name: Oturum adi.
        overall: Genel derece.
        rows: Karne satirlari.
        info: Bilgi amacli degerler.

    Returns:
        Markdown metni.
    """
    lines = [
        f'# Karne: {name}', '',
        f'**Genel durum: {overall}** (en kotu olcut). Esikler oneridir, olcume dayanmaz.', '',
        '| Olcut | Deger | Birim | Yesil siniri | Durum |', '|---|---|---|---|---|',
    ]
    for row in rows:
        lines.append(
            f"| {row['label']} | {_format_value(row['value'])} | {row['unit']} "
            f"| {row['green']} | {row['grade']} |")
    lines += [
        '', 'Duvar mesafesinde iki satirdan birinin yesil olmasi yeterlidir.', '', '## Bilgi', '']
    lines += [f'- {key}: {value}' for key, value in info.items()]
    return '\n'.join(lines) + '\n'


def analyze_session(session_dir: Path, thresholds_path: Path) -> str:
    """Oturumu cozumleyip metrics.json, karne.md ve plots/ yazar.

    Args:
        session_dir: Oturum klasoru; icinde bag/ olmali.
        thresholds_path: Esik dosyasi.

    Returns:
        Genel derece.
    """
    data = read_bag(session_dir / 'bag')
    rows = monitor.load_rows(session_dir / 'resources.csv')
    values: Metrics = _sensor_metrics(data)
    motion, totals = _motion_metrics(data)
    values.update(motion)
    values.update(_reference_metrics(data, session_dir))
    values.update(monitor.summarize(rows))
    values['dropped_scans_count'] = data.dropped_scans
    thresholds = yaml.safe_load(thresholds_path.read_text())
    table = scorecard(values, thresholds)
    overall = overall_grade(table)
    near = data.near_beam_fraction
    scan = calc.rate_stats(data.scan_recv_s)
    wheel = calc.rate_stats(data.wheel_recv_s)
    info = {
        'scan_hz': scan.mean_hz if scan else None,
        'wheel_odom_hz': wheel.mean_hz if wheel else None,
        'range_max_m': data.range_max_m,
        'beam_counts': data.beam_counts,
        'self_hit_beam_pct': (
            float(np.mean(near > SELF_HIT_FRACTION) * 100.0) if near.size else None),
        **totals,
    }
    (session_dir / 'metrics.json').write_text(json.dumps(
        {'overall': overall, 'metrics': values, 'info': info, 'scorecard': table}, indent=2))
    (session_dir / 'karne.md').write_text(
        render_markdown(session_dir.name, overall, table, info))
    save_plots(data, rows, session_dir / 'plots')
    return overall
