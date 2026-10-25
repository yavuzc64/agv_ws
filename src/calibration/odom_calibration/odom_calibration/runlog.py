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

"""Kosu kaydi ve ozetleri (saf mantik, ROS yok): CSV satirlari, JSON ozet, results.jsonl."""

import csv
import json
import math
import os
import re
import statistics
from typing import Any, Dict, List, Optional

from .calib_math import wrap_angle

COLUMNS = [
    't', 'stamp', 'seg', 'phase', 'x', 'y', 'yaw', 'odom_v', 'odom_w', 'cmd_v', 'cmd_w',
    'cmd_published', 'joint_left', 'joint_right', 'joint_left_vel', 'joint_right_vel',
    'rpm_ch1', 'rpm_ch2', 'amps_ch1', 'amps_ch2', 'fault_flags', 'motor_flags_ch1',
    'motor_flags_ch2', 'battery_v', 'temp_mcu_c', 'temp_heatsink_1_c', 'link', 'diag_level',
    'count_rate_hz', 'bad_lines', 'nacks', 'odom_glitches',
]

STEADY_SKIP_S = 1.5
"""Parca basladiktan sonra rampa icin yok sayilan sure [s]."""


def default_log_root() -> str:
    """Kayit kok dizinini (~/agv_ws/test_logs) verir."""
    return os.path.join(os.path.expanduser('~'), 'agv_ws', 'test_logs')


def session_dir(root: str, session: str) -> str:
    """Oturum klasorunu olusturur ve yolunu verir."""
    path = os.path.join(root, session)
    os.makedirs(path, exist_ok=True)
    return path


def next_run_name(directory: str, test: str) -> str:
    """Henuz .csv/.json dosyasi olmayan en kucuk n icin '<test>_<n>' adini verir."""
    n = 1
    while any(os.path.exists(os.path.join(directory, f'{test}_{n}{ext}'))
              for ext in ('.csv', '.json')):
        n += 1
    return f'{test}_{n}'


def write_csv(path: str, rows: List[dict]) -> None:
    """Kosu satirlarini COLUMNS sirasiyla CSV olarak yazar; eksik deger bos kalir."""
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow({k: ('' if r.get(k) is None else r.get(k)) for k in COLUMNS})


def read_csv(path: str) -> List[dict]:
    """CSV dosyasini sozluk satirlari olarak okur."""
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def write_json(path: str, data: Any) -> None:
    """Veriyi girintili ve sirali anahtarlarla JSON olarak yazar."""
    with open(path, 'w') as f:
        json.dump(data, f, indent=2, sort_keys=True, default=_json_default)
        f.write('\n')


def read_json(path: str) -> Any:
    """JSON dosyasini okur."""
    with open(path) as f:
        return json.load(f)


def append_jsonl(path: str, data: Any) -> None:
    """Veriyi JSON satiri olarak dosyanin sonuna ekler."""
    with open(path, 'a') as f:
        f.write(json.dumps(data, sort_keys=True, default=_json_default) + '\n')


def read_jsonl(path: str) -> List[Any]:
    """JSON satirli dosyayi okur; dosya yoksa bos liste dondurur."""
    if not os.path.exists(path):
        return []
    out = []
    with open(path) as f:
        for line in f:
            if line.strip():
                out.append(json.loads(line))
    return out


def _json_default(o: Any) -> Any:
    """JSON kodlayicinin bilmedigi turler icin: sonlu olmayan float None, kume/demet liste olur."""
    if isinstance(o, float) and not math.isfinite(o):
        return None
    if isinstance(o, (set, tuple)):
        return list(o)
    raise TypeError(f'not JSON serializable: {type(o)}')


def _clean(o: Any) -> Any:
    """Sonlu olmayan (NaN, sonsuz) float degerlerini ozyinelemeli olarak None yapar."""
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    return o


def clean(o: Any) -> Any:
    """Sonlu olmayan (NaN, sonsuz) degerleri None yapar (_clean icin acik ad)."""
    return _clean(o)


def _f(v: Any) -> Optional[float]:
    """Degeri sonlu float'a cevirir; cevrilemezse None."""
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def _col(rows: List[dict], key: str) -> List[float]:
    """Satirlardaki sonlu sayisal degerleri sutun olarak verir."""
    return [x for x in (_f(r.get(key)) for r in rows) if x is not None]


def _mean(v: List[float]) -> Optional[float]:
    """Ortalama; bos listede None."""
    return statistics.fmean(v) if v else None


def _std(v: List[float]) -> Optional[float]:
    """Orneklem standart sapmasi; tek degerde 0, bos listede None."""
    return statistics.stdev(v) if len(v) > 1 else (0.0 if v else None)


def _flags(rows: List[dict], key: str) -> List[str]:
    """Sutunda gorulen bayrak adlarini ("none" haric) sirali liste olarak verir."""
    seen = set()
    for r in rows:
        for name in str(r.get(key) or '').split(','):
            if name and name != 'none':
                seen.add(name)
    return sorted(seen)


def _delta(rows: List[dict], key: str) -> Optional[float]:
    """Sutunun son ve ilk degeri arasindaki farki verir; iki deger yoksa None."""
    v = _col(rows, key)
    return None if len(v) < 2 else v[-1] - v[0]


def steady_stats(rows: List[dict]) -> Optional[Dict[str, Any]]:
    """Hareketli bir parcanin sabit hiz kisminin ortalama ve sapmalarini hesaplar.

    Args:
        rows: Yalnizca o parcanin sabit hiz satirlari.

    Returns:
        Istatistik sozlugu; satir yoksa None.
    """
    if not rows:
        return None
    return {
        'n': len(rows),
        'odom_v_mean': _mean(_col(rows, 'odom_v')), 'odom_v_std': _std(_col(rows, 'odom_v')),
        'odom_w_mean': _mean(_col(rows, 'odom_w')), 'odom_w_std': _std(_col(rows, 'odom_w')),
        'rpm_ch1_mean': _mean(_col(rows, 'rpm_ch1')),
        'rpm_ch2_mean': _mean(_col(rows, 'rpm_ch2')),
        'amps_ch1_mean': _mean(_col(rows, 'amps_ch1')),
        'amps_ch2_mean': _mean(_col(rows, 'amps_ch2')),
    }


def _rest_time(rows: List[dict], t_mark: float) -> float:
    """t_mark'tan, hizlar kalici olarak durus esiklerinin altina inene kadar gecen sure [s]."""
    after = [r for r in rows if _f(r.get('t')) is not None and _f(r['t']) >= t_mark]
    last_moving = None
    for r in after:
        v, w = _f(r.get('odom_v')), _f(r.get('odom_w'))
        if (v is not None and abs(v) >= 0.01) or (w is not None and abs(w) >= 0.02):
            last_moving = _f(r['t'])
    if last_moving is None:
        return 0.0
    return last_moving - t_mark


def build_summary(rows: List[dict], marks: List[dict], completed: bool,
                  abort_reason: Optional[str]) -> Dict[str, Any]:
    """Bir kosunun ozetini CSV satirlarindan ve parca isaretlerinden cikarir.

    Args:
        rows: Kosunun CSV satirlari.
        marks: Parca isaretleri: {name, index, t_start, t_end, silent, action, stop_on, v, w,
            duration} sozlukleri.
        completed: Kosu sonuna kadar tamamlandi mi.
        abort_reason: Durdurma nedeni ya da None.

    Returns:
        Ozet sozlugu; satir yoksa final_pose None olur.
    """
    out = {'completed': completed, 'abort_reason': abort_reason, 'rows': len(rows)}
    if not rows:
        out['final_pose'] = None
        return out
    t = _col(rows, 't')
    out['duration_s'] = t[-1] - t[0] if t else None
    last = rows[-1]
    yaw_u = _f(last.get('yaw')) or 0.0
    out['final_pose'] = {
        'x': _f(last.get('x')) or 0.0, 'y': _f(last.get('y')) or 0.0,
        'yaw_rad': wrap_angle(yaw_u), 'yaw_unwrapped_rad': yaw_u,
    }
    xs, ys = _col(rows, 'x'), _col(rows, 'y')
    out['path_length_m'] = sum(math.hypot(xs[i + 1] - xs[i], ys[i + 1] - ys[i])
                               for i in range(len(xs) - 1))
    out['max_abs'] = {'x': max(map(abs, xs), default=None), 'y': max(map(abs, ys), default=None),
                      'yaw': max(map(abs, _col(rows, 'yaw')), default=None)}
    out['wheel_angle_left_rad'] = _delta(rows, 'joint_left')
    out['wheel_angle_right_rad'] = _delta(rows, 'joint_right')
    batt = _col(rows, 'battery_v')
    out['battery_v_start'], out['battery_v_end'] = (batt[0], batt[-1]) if batt else (None, None)
    out['temp_mcu_c_max'] = max(_col(rows, 'temp_mcu_c'), default=None)
    out['temp_heatsink_1_c_max'] = max(_col(rows, 'temp_heatsink_1_c'), default=None)
    out['amps_ch1_max'] = max(_col(rows, 'amps_ch1'), default=None)
    out['amps_ch2_max'] = max(_col(rows, 'amps_ch2'), default=None)
    rate = _col(rows, 'count_rate_hz')
    out['count_rate_hz_min'] = min(rate, default=None)
    out['motor_flags_seen'] = sorted(set(_flags(rows, 'motor_flags_ch1')) |
                                     set(_flags(rows, 'motor_flags_ch2')))
    out['fault_flags_seen'] = _flags(rows, 'fault_flags')
    out['final_fault_flags'] = rows[-1].get('fault_flags') or None
    for key in ('bad_lines', 'nacks', 'odom_glitches'):
        out[key + '_delta'] = _delta(rows, key)

    segs = []
    for m in marks:
        seg_rows = [r for r in rows
                    if r.get('seg') == m['index'] or str(r.get('seg')) == str(m['index'])]
        s = {k: m.get(k) for k in ('name', 'index', 't_start', 't_end', 'v', 'w')}
        move = [r for r in seg_rows if r.get('phase') == 'move' and _f(r.get('t')) is not None
                and _f(r['t']) >= m['t_start'] + STEADY_SKIP_S]
        if (m.get('v') or m.get('w')) and not m.get('silent'):
            s['steady'] = steady_stats(move)
        if m.get('silent') or m.get('action'):
            # Durma, bu parcanin basladigi andan (komut kesme / servis cagrisi) olculur.
            before = [r for r in rows if _f(r.get('t')) is not None and _f(r['t']) <= m['t_start']]
            after = [r for r in rows if _f(r.get('t')) is not None and _f(r['t']) >= m['t_start']]
            if before and after:
                p0 = (_f(before[-1].get('x')), _f(before[-1].get('y')))
                p1 = (_f(after[-1].get('x')), _f(after[-1].get('y')))
                if None not in p0 + p1:
                    s['odom_stop_distance_m'] = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
                v0 = _f(before[-1].get('odom_v'))
                s['odom_speed_at_cut'] = v0
                s['odom_stop_time_s'] = _rest_time(rows, m['t_start'])
        segs.append(s)
    out['segments'] = segs
    return out


def slug(text: str) -> str:
    """Metni dosya adinda guvenle kullanilabilecek hale getirir."""
    return re.sub(r'[^A-Za-z0-9_.-]+', '_', text).strip('_')
