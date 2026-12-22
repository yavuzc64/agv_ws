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

"""results.jsonl icin duz metin ozet (cevrimdisi; operatore gosterilen metin Turkcedir)."""

import math
from typing import Any, Callable, Dict, Iterable, List, Optional

from . import calib_math as cm


def _g(d: Any, *keys: str) -> Any:
    """Ic ice sozlukte anahtar zincirini izler; yol yoksa None dondurur."""
    for k in keys:
        if not isinstance(d, dict):
            return None
        d = d.get(k)
    return d


def _fmt(v: Optional[float], spec: str = '.4f', unit: str = '') -> str:
    """Sayiyi bicimler; None icin '-' dondurur."""
    return '-' if v is None else f'{v:{spec}}{unit}'


def _agg(values: Iterable[Optional[float]], spec: str = '.4f', unit: str = '') -> str:
    """Degerlerin 'ortalama +/- sapma (n=..)' metnini verir; deger yoksa '-'."""
    m, s, n = cm.mean_std(values)
    if n == 0:
        return '-'
    return f'{m:{spec}}{unit} +/- {s:{spec}}{unit} (n={n})'


def _group(rows: List[dict], key_fn: Callable[[dict], Any]) -> Dict[Any, List[dict]]:
    """Kayitlari anahtar fonksiyonuna gore gruplar."""
    g: Dict[Any, List[dict]] = {}
    for r in rows:
        g.setdefault(key_fn(r), []).append(r)
    return g


def _stationary_lines(rows: List[dict]) -> List[str]:
    """T1 kayitlari icin ozet satirlari."""
    out = []
    for r in rows:
        s = r.get('suggestion') or {}
        verdict = 'GECTI' if s.get('pass') else 'KALDI'
        out.append(f'  {r["name"]}: kayma x={_fmt(s.get("drift_x_mm"), ".2f")} mm '
                   f'y={_fmt(s.get("drift_y_mm"), ".2f")} mm '
                   f'yaw={_fmt(s.get("drift_yaw_deg"), ".3f")} derece -> {verdict}')
    return out


def _speed_lines(rows: List[dict]) -> List[str]:
    """T2 kayitlari icin ozet satirlari."""
    out = []
    for r in rows:
        s = r.get('suggestion') or {}
        out.append(f'  {r["name"]}: komut {_fmt(s.get("command_mps"), "+.2f")} m/s, odom '
                   f'{_fmt(s.get("odom_v_mean_mps"), ".3f")} m/s '
                   f'(hata {_fmt(s.get("speed_error_pct"), ".2f", " %")}), '
                   f'RPM hata ch1 {_fmt(s.get("rpm_ch1_error_pct"), ".1f", " %")} '
                   f'ch2 {_fmt(s.get("rpm_ch2_error_pct"), ".1f", " %")}, '
                   f'bayrak {s.get("motor_flags_seen") or "-"}')
    return out


def _stop_lines(rows: List[dict]) -> List[str]:
    """T8 kayitlari icin ozet satirlari."""
    out = []
    for r in rows:
        seg = next((s for s in (_g(r, 'summary', 'segments') or [])
                    if 'odom_stop_distance_m' in s), {})
        ph = r.get('physical') or {}
        out.append(f'  {r["name"]} ({_g(r, "meta", "case")}, {_g(r, "meta", "speed")} m/s): '
                   f'odom durma {_fmt(seg.get("odom_stop_distance_m"), ".3f", " m")} / '
                   f'{_fmt(seg.get("odom_stop_time_s"), ".2f", " s")}; olculen '
                   f'{_fmt(ph.get("stop_distance_cm"), ".0f", " cm")}, '
                   f'sarsinti {ph.get("jolt") or "-"}')
    return out


def format_records(records: List[dict]) -> str:
    """Sonuc kayitlarindan ozet tablosunun metnini uretir.

    Args:
        records: results.jsonl kayitlari.

    Returns:
        Test koduna gore gruplanmis cok satirli metin.
    """
    out: List[str] = []
    by_test: Dict[Any, List[dict]] = {}
    for r in records:
        by_test.setdefault(r.get('test'), []).append(r)
    for test in sorted(k for k in by_test if k):
        all_rows = by_test[test]
        stopped = [r for r in all_rows if _is_stopped(r)]
        rows = [r for r in all_rows if not _is_stopped(r)]
        note = f' ({len(stopped)} durdurulmus, ortalamaya girmedi)' if stopped else ''
        out.append(f'== {test}: {len(all_rows)} kosu{note}')
        if test in ('T3', 'T6'):
            out += _straight(rows)
        elif test == 'T4':
            out += _spin(rows)
        elif test in ('T5', 'T7'):
            out += _closure(rows)
        elif test == 'T1':
            out += _stationary_lines(rows)
        elif test == 'T2':
            out += _speed_lines(rows)
        elif test == 'T8':
            out += _stop_lines(rows)
        out += _stopped_lines(stopped)
        out.append('')
    return '\n'.join(out)


def _is_stopped(record: dict) -> bool:
    """Kosu guvenlik nedeniyle ya da Ctrl+C ile yarida kesildiyse True verir."""
    return _g(record, 'summary', 'completed') is False


def _stopped_lines(rows: List[dict]) -> List[str]:
    """Durdurulmus kosular icin neden satirlari; bu kosular istatistige girmez."""
    return [f'  {r["name"]}: DURDURULDU - {_g(r, "summary", "abort_reason") or "neden yok"}'
            for r in rows]


def _straight(rows: List[dict]) -> List[str]:
    """T3/T6 icin kosu satirlari ve hiz basina toplu istatistik."""
    out = []
    for r in rows:
        s = r.get('suggestion') or {}
        out.append(
            f'  {r["name"]} {_g(r, "meta", "direction")} {_g(r, "meta", "speed")} m/s: '
            f'r_sol={_fmt(s.get("wheel_radius_left_m"), ".5f")} '
            f'r_sag={_fmt(s.get("wheel_radius_right_m"), ".5f")} '
            f'mesafe hata {_fmt(s.get("distance_error_pct"), "+.2f", " %")} '
            f'yon(olc/odom) {_fmt(s.get("heading_measured_deg"), ".2f")}/'
            f'{_fmt(s.get("heading_odom_deg"), ".2f")} derece')
    for speed, grp in sorted(_group(rows, lambda r: _g(r, 'meta', 'speed')).items(),
                             key=lambda kv: (kv[0] is None, kv[0])):
        sugg = [r.get('suggestion') or {} for r in grp]
        out.append(f'  -- hiz {speed} m/s, {len(grp)} kosu:')
        out.append('     r_sol   : '
                   f'{_agg([s.get("wheel_radius_left_m") for s in sugg], ".5f", " m")}')
        out.append('     r_sag   : '
                   f'{_agg([s.get("wheel_radius_right_m") for s in sugg], ".5f", " m")}')
        out.append('     r_ortak : '
                   f'{_agg([s.get("wheel_radius_mean_m") for s in sugg], ".5f", " m")}')
        out.append('     sag/sol : '
                   f'{_agg([s.get("radius_ratio_right_over_left") for s in sugg], ".4f")}')
    out.append("  Not: yeni wheel_radius onerisini yaml'a islemeden once birlikte teyit edelim.")
    return out


def _spin(rows: List[dict]) -> List[str]:
    """T4 icin kosu satirlari, yon basina ve toplu iz genisligi onerisi."""
    out = []
    for r in rows:
        s = r.get('suggestion') or {}
        out.append(
            f'  {r["name"]} {_g(r, "meta", "direction")}: '
            f'odom {_fmt(s.get("odom_rotation_deg"), ".1f")} derece '
            f'gercek {_fmt(s.get("real_rotation_deg"), ".1f")} derece '
            f'track onerisi {_fmt(s.get("track_width_suggested_m"), ".4f", " m")}')
    for d, grp in sorted(_group(rows, lambda r: _g(r, 'meta', 'direction')).items(),
                         key=lambda kv: str(kv[0])):
        sugg = [r.get('suggestion') or {} for r in grp]
        out.append(f'  -- {d}: track '
                   f'{_agg([s.get("track_width_suggested_m") for s in sugg], ".4f", " m")}')
    sugg_all = [(r.get('suggestion') or {}).get('track_width_suggested_m') for r in rows]
    out.append(f'  -- tumu: track {_agg(sugg_all, ".4f", " m")}')
    out.append("  Not: once T3'ten wheel_radius'u isleyip surucuyu yeniden baslat, "
               "T4'u ondan sonra yap.")
    return out


def _closure(rows: List[dict]) -> List[str]:
    """T5/T7 icin baslangic cercevesinde poz hatasi satirlari."""
    out = []
    for r in rows:
        e = (r.get('suggestion') or {}).get('pose_error') or {}
        dyaw = None if e.get('dyaw_rad') is None else math.degrees(e['dyaw_rad'])
        out.append(f'  {r["name"]} {_g(r, "meta", "direction")}: '
                   f'odom-olculen dx={_fmt(e.get("dx_m"), "+.3f")} '
                   f'dy={_fmt(e.get("dy_m"), "+.3f")} m, |e|={_fmt(e.get("dist_m"), ".3f")} m, '
                   f'dyaw={_fmt(dyaw, "+.2f")} derece')
    out.append('  Not: T5 icin iz genisligi/yaricap onerisi: odom_calibration umbmark.')
    return out
