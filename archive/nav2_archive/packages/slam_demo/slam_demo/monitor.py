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

"""Islem gucu ve bellek kaydi: CPU ve RAM'i ROS'a dokunmadan CSV'ye yazar."""

import csv
import os
from pathlib import Path
import signal
import time
from types import FrameType
from typing import Dict, List, Optional

import numpy as np
import psutil

WATCHED = (
    'async_slam_toolbox_node',
    'urg_node_driver',
    'roboteq_node',
    'robot_state_publisher',
    'udp_teleop_node',
)
BYTES_PER_MB = 1024.0 * 1024.0
SECONDS_PER_MINUTE = 60.0


def find_watched(process: psutil.Process) -> Optional[str]:
    """Surecin izlenen dugumlerden hangisi oldugunu bulur.

    Args:
        process: Incelenecek surec.

    Returns:
        Dugum adi; izlenmiyorsa None.
    """
    try:
        # Python dugumlerinde dugum adi yorumlayicidan sonra, ikinci argumandadir.
        names = [os.path.basename(item) for item in process.cmdline()[:2]]
    except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
        return None
    for name in WATCHED:
        if name in names:
            return name
    return None


def sample_row(processes: Dict[str, psutil.Process]) -> Dict[str, float]:
    """Sistem ve izlenen dugumlerin anlik olcumunu alir.

    Args:
        processes: Bulunan dugumler; olen surec buradan silinir.

    Returns:
        CSV satiri.
    """
    for process in psutil.process_iter():
        name = find_watched(process)
        if name and name not in processes:
            processes[name] = process
    row = {
        'time_s': time.time(),
        'cpu_total_pct': psutil.cpu_percent(interval=None),
        'mem_total_pct': psutil.virtual_memory().percent,
    }
    for name in WATCHED:
        row[f'{name}_cpu_pct'] = float('nan')
        row[f'{name}_rss_mb'] = float('nan')
        if name not in processes:
            continue
        try:
            row[f'{name}_cpu_pct'] = processes[name].cpu_percent(interval=None)
            row[f'{name}_rss_mb'] = processes[name].memory_info().rss / BYTES_PER_MB
        except psutil.NoSuchProcess:
            del processes[name]
    return row


def run_monitor(out_path: Path, period_s: float) -> None:
    """Sinyal gelene kadar periyodik olcum alip CSV'ye yazar.

    Args:
        out_path: CSV yolu.
        period_s: Olcum periyodu [s].
    """
    stop = {'requested': False}

    def request_stop(_signal: int, _frame: Optional[FrameType]) -> None:
        """Dongunun bitmesini ister."""
        stop['requested'] = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    processes: Dict[str, psutil.Process] = {}
    fields = ['time_s', 'cpu_total_pct', 'mem_total_pct']
    for name in WATCHED:
        fields += [f'{name}_cpu_pct', f'{name}_rss_mb']
    with open(out_path, 'w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        psutil.cpu_percent(interval=None)
        while not stop['requested']:
            time.sleep(period_s)
            writer.writerow(sample_row(processes))
            stream.flush()


def load_rows(csv_path: Path) -> List[Dict[str, float]]:
    """Kaynak CSV'sini okur.

    Args:
        csv_path: resources.csv yolu.

    Returns:
        Satirlar; dosya yoksa bos liste.
    """
    if not csv_path.exists():
        return []
    with open(csv_path, newline='') as stream:
        reader = csv.DictReader(stream)
        return [{key: float(value) for key, value in row.items()} for row in reader]


def summarize(rows: List[Dict[str, float]]) -> Dict[str, Optional[float]]:
    """Kaynak satirlarini karne olcutlerine indirger.

    Args:
        rows: load_rows ciktisi.

    Returns:
        cpu_total_p95_pct, mem_total_max_pct ve slam_rss_growth_mb_per_min.
    """
    result: Dict[str, Optional[float]] = {
        'cpu_total_p95_pct': None, 'mem_total_max_pct': None, 'slam_rss_growth_mb_per_min': None}
    if len(rows) < 2:
        return result
    result['cpu_total_p95_pct'] = float(np.percentile([r['cpu_total_pct'] for r in rows], 95))
    result['mem_total_max_pct'] = float(max(r['mem_total_pct'] for r in rows))
    times = np.array([r['time_s'] for r in rows])
    rss = np.array([r['async_slam_toolbox_node_rss_mb'] for r in rows])
    valid = np.isfinite(rss)
    if np.count_nonzero(valid) >= 2:
        # Dogru uydurma: anlik sicramalar yerine surekli artisi olcer.
        slope_mb_per_s = np.polyfit(times[valid] - times[0], rss[valid], 1)[0]
        result['slam_rss_growth_mb_per_min'] = float(slope_mb_per_s * SECONDS_PER_MINUTE)
    return result
