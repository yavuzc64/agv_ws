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

"""Kalibrasyon sonuclarinin kaydi ve ozeti (saf mantik, ROS yok)."""

import json
import math
import os
import re
from typing import List, Optional, Tuple


def default_log_root() -> str:
    """Kayit kok dizinini (~/agv_ws/test_logs) verir; odom_calibration ile ayni yer."""
    return os.path.join(os.path.expanduser('~'), 'agv_ws', 'test_logs')


def session_dir(root: str, session: str) -> str:
    """Oturum klasorunu olusturur ve yolunu verir."""
    path = os.path.join(root, session)
    os.makedirs(path, exist_ok=True)
    return path


def next_name(directory: str, prefix: str) -> str:
    """Henuz dosyasi olmayan en kucuk n icin '<prefix>_<n>' adini verir."""
    n = 1
    while os.path.exists(os.path.join(directory, f'{prefix}_{n}.json')):
        n += 1
    return f'{prefix}_{n}'


def save_json(directory: str, prefix: str, data: dict) -> str:
    """Veriyi siradaki numarayla '<prefix>_<n>.json' olarak yazar ve yolunu verir."""
    path = os.path.join(directory, next_name(directory, prefix) + '.json')
    with open(path, 'w') as f:
        json.dump(data, f, indent=2, sort_keys=True)
        f.write('\n')
    return path


def load_all(directory: str, prefix: str) -> List[dict]:
    """'<prefix>_<n>.json' dosyalarini n sirasiyla okur; klasor yoksa bos liste verir."""
    if not os.path.isdir(directory):
        return []
    found = []
    for name in os.listdir(directory):
        m = re.fullmatch(re.escape(prefix) + r'_(\d+)\.json', name)
        if m:
            found.append((int(m.group(1)), name))
    out = []
    for _, name in sorted(found):
        with open(os.path.join(directory, name)) as f:
            record = json.load(f)
        record['name'] = name[:-5]
        out.append(record)
    return out


def mean_std(values: List[float]) -> Tuple[Optional[float], Optional[float]]:
    """Ortalama ve orneklem standart sapmasi; bos listede (None, None), tekte sapma 0."""
    if not values:
        return None, None
    mean = sum(values) / len(values)
    if len(values) == 1:
        return mean, 0.0
    return mean, math.sqrt(sum((v - mean) ** 2 for v in values) / (len(values) - 1))


def apply_command(bias: Optional[float], scale: Optional[float],
                  variance: Optional[float]) -> str:
    """Olculen degerleri imu_calibration_node parametresi olarak veren komut satiri."""
    parts = ['ros2 run imu_calibration imu_calibration_node --ros-args']
    if bias is not None:
        parts.append(f'-p gyro_bias_z:={bias:.6f}')
    if scale is not None:
        parts.append(f'-p gyro_scale_z:={scale:.5f}')
    if variance is not None:
        parts.append(f'-p gyro_variance:={variance:.3e}')
    return ' '.join(parts)


def format_summary(bias_runs: List[dict], scale_runs: List[dict]) -> List[str]:
    """Bias ve olcek kayitlarindan operatore gosterilecek ozet satirlarini uretir.

    Args:
        bias_runs: imu_bias_<n>.json kayitlari.
        scale_runs: imu_scale_<n>.json kayitlari.

    Returns:
        Metin satirlari; sonda uygulanacak komut.
    """
    out: List[str] = []
    good_bias = [r for r in bias_runs if r.get('stationary')]
    for r in bias_runs:
        flag = '' if r.get('stationary') else f'  SAYILMADI: {r.get("reason")}'
        out.append(f'  {r["name"]}: bias {r["bias_rad_s"]:+.5f} rad/s '
                   f'({r["drift_deg_per_min"]:+.2f} derece/dk), std {r["std_rad_s"]:.5f}, '
                   f'n={r["n"]}{flag}')
    bias, bias_std = mean_std([r['bias_rad_s'] for r in good_bias])
    if bias is not None:
        out.append(f'  -> bias ortalamasi {bias:+.5f} +/- {bias_std:.5f} rad/s '
                   f'(n={len(good_bias)})')
    for r in scale_runs:
        flag = '' if r.get('sign_ok') else '  ISARET TERS (eksen/TF hatasi suphesi)'
        out.append(f'  {r["name"]} {r["direction"]}: IMU {r["imu_deg"]:+.1f} derece, '
                   f'gercek {r["real_deg"]:+.1f} derece, olcek {r["scale"]:.4f}{flag}')
    good_scale = [r['scale'] for r in scale_runs if r.get('sign_ok')]
    scale, scale_std = mean_std(good_scale)
    if scale is not None:
        out.append(f'  -> olcek ortalamasi {scale:.4f} +/- {scale_std:.4f} (n={len(good_scale)})')
    if not bias_runs and not scale_runs:
        return ['Sonuc yok.']
    variance = None
    if good_bias:
        variance = sum(r['variance'] for r in good_bias) / len(good_bias)
    out.append('Uygulama komutu (otomatik uygulanmaz):')
    out.append('  ' + apply_command(bias, scale, variance))
    return out
