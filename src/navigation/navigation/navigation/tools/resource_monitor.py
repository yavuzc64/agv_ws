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

"""Surec basina CPU ve RSS'i periyodik tablo ve CSV olarak yazan komut satiri araci.

Kaynak: archive/nav2_archive/docs/TEK_KAT_YOL_HARITASI.md S1 madde 2.7 ve 3
(taban olcumu, oneri: kalici CPU yuzde 70
altinda). ROS gerekmez, yalniz /proc okunur. Kullanim:
    ros2 run navigation resource_monitor --interval 2 --csv ~/agv_ws/test_logs/cpu_taban.csv
Cikista (Ctrl-C ya da --duration) etiket basina ortalama ve tepe ozeti basilir.
"""

import argparse
import csv
import os
import sys
import time
from typing import Dict, Optional, Sequence, TextIO

from navigation.core.process_stats import (
    compute_label_usage, DEFAULT_PATTERNS, LabelUsage, parse_system_jiffies,
    parse_used_memory_bytes, ProcessSnapshot, system_cpu_percent, SYSTEM_LABEL,
    take_snapshots, UsageSummary)

_MIB = 1024 * 1024
_CSV_HEADER = ['time_s', 'label', 'processes', 'cpu_percent', 'rss_mb']


def build_parser() -> argparse.ArgumentParser:
    """Komut satiri argumanlarini tanimlar.

    Returns:
        Hazir ayristirici.
    """
    parser = argparse.ArgumentParser(
        description='Surec basina CPU (100 = bir cekirdek) ve RSS izler.')
    parser.add_argument('--interval', type=float, default=2.0, help='olcum araligi [s]')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='toplam sure [s]; 0 = Ctrl-C ile durdurulana dek')
    parser.add_argument('--csv', default='', help='CSV dosyasi; bos = yazma')
    parser.add_argument('--quiet', action='store_true',
                        help='olcum tablolarini basma; yalniz cikista ozet')
    parser.add_argument('--patterns', nargs='+', default=list(DEFAULT_PATTERNS),
                        help='komut satirinda aranan metinler (ilk eslesen etiket olur)')
    return parser


def format_table(
        elapsed_s: float, system_percent: float, used_bytes: int,
        usage: Dict[str, LabelUsage], core_count: int) -> str:
    """Bir olcumun ekran tablosunu hazirlar.

    Args:
        elapsed_s: Baslangictan gecen sure [s].
        system_percent: Tum cekirdeklerin ortalama doluluk yuzdesi.
        used_bytes: Sistemde kullanilan bellek [bayt].
        usage: Etiket -> kullanim.
        core_count: Cekirdek sayisi (100 yuzde x cekirdek = tam doluluk).

    Returns:
        Cok satirli metin.
    """
    lines = [f'--- t={elapsed_s:7.1f} s  SISTEM CPU {system_percent:5.1f} %  '
             f'bellek {used_bytes / _MIB:7.0f} MB  ({core_count} cekirdek) ---',
             f'{"surec":26s} {"adet":>4s} {"CPU %":>7s} {"RSS MB":>8s}']
    for label, item in sorted(usage.items(), key=lambda kv: -kv[1].cpu_percent):
        lines.append(f'{label:26s} {item.process_count:4d} {item.cpu_percent:7.1f} '
                     f'{item.rss_bytes / _MIB:8.1f}')
    return '\n'.join(lines)


def format_summary(summary: UsageSummary) -> str:
    """Olcum sonu ozet tablosunu hazirlar.

    Args:
        summary: Biriken ozet.

    Returns:
        Cok satirli metin.
    """
    lines = ['=== OZET (CPU: 100 = bir cekirdek; SYSTEM satiri tum cekirdek yuzdesi) ===',
             f'{"etiket":26s} {"ort CPU":>8s} {"tepe CPU":>9s} '
             f'{"ilk MB":>8s} {"tepe MB":>8s} {"son MB":>8s}']
    for label, mean, peak, first, rss_peak, last in summary.rows():
        lines.append(f'{label:26s} {mean:8.1f} {peak:9.1f} '
                     f'{first / _MIB:8.1f} {rss_peak / _MIB:8.1f} {last / _MIB:8.1f}')
    return '\n'.join(lines)


def _write_csv_rows(
        writer, elapsed_s: float, system_percent: float, used_bytes: int,
        usage: Dict[str, LabelUsage]) -> None:
    """Bir olcumun satirlarini CSV'ye yazar."""
    writer.writerow([f'{elapsed_s:.2f}', SYSTEM_LABEL, 0, f'{system_percent:.2f}',
                     f'{used_bytes / _MIB:.1f}'])
    for label, item in usage.items():
        writer.writerow([f'{elapsed_s:.2f}', label, item.process_count,
                         f'{item.cpu_percent:.2f}', f'{item.rss_bytes / _MIB:.1f}'])


def _read_system() -> tuple:
    """Sistem jiffy sayilarini ve kullanilan bellegi okur."""
    with open('/proc/stat', encoding='utf-8') as handle:
        jiffies = parse_system_jiffies(handle.read())
    with open('/proc/meminfo', encoding='utf-8') as handle:
        used_bytes = parse_used_memory_bytes(handle.read())
    return jiffies, used_bytes


def _record_summary(
        summary: UsageSummary, system_percent: float, used_bytes: int,
        usage: Dict[str, LabelUsage]) -> None:
    """Bir olcumu ozete ekler."""
    summary.add(SYSTEM_LABEL, system_percent, used_bytes)
    for label, item in usage.items():
        summary.add(label, item.cpu_percent, item.rss_bytes)


def run_monitor(
        args: argparse.Namespace, csv_file: Optional[TextIO], summary: UsageSummary) -> None:
    """Olcum dongusunu calistirir; ekrana, istenirse CSV'ye yazar ve ozete biriktirir.

    Ozet disaridan verilir: Ctrl-C donguyu keserse biriken deger kaybolmasin.

    Args:
        args: Ayristirilmis argumanlar.
        csv_file: Acik CSV dosyasi ya da None.
        summary: Olcumlerin eklendigi ozet.
    """
    page_size = os.sysconf('SC_PAGE_SIZE')
    clk_tck = os.sysconf('SC_CLK_TCK')
    writer = csv.writer(csv_file) if csv_file else None
    if writer:
        writer.writerow(_CSV_HEADER)
    previous: Dict[int, ProcessSnapshot] = take_snapshots(
        args.patterns, page_size, exclude_pid=os.getpid())
    previous_system, _ = _read_system()
    start = previous_time = time.monotonic()
    while args.duration <= 0.0 or previous_time - start < args.duration:
        time.sleep(args.interval)
        now = time.monotonic()
        current = take_snapshots(args.patterns, page_size, exclude_pid=os.getpid())
        system, used_bytes = _read_system()
        usage = compute_label_usage(previous, current, now - previous_time, clk_tck)
        percent = system_cpu_percent(previous_system, system)
        if not args.quiet:
            print(format_table(now - start, percent, used_bytes, usage, os.cpu_count() or 1),
                  flush=True)
        if writer:
            _write_csv_rows(writer, now - start, percent, used_bytes, usage)
            csv_file.flush()
        _record_summary(summary, percent, used_bytes, usage)
        previous, previous_system, previous_time = current, system, now


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Komut satiri giris noktasi.

    Args:
        argv: Argumanlar (None ise sys.argv).

    Returns:
        Cikis kodu.
    """
    args = build_parser().parse_args(argv)
    if args.interval <= 0.0:
        print('--interval sifirdan buyuk olmali', file=sys.stderr)
        return 2
    summary = UsageSummary()
    csv_path = os.path.expanduser(args.csv)
    csv_file = open(csv_path, 'w', newline='', encoding='utf-8') if csv_path else None
    try:
        run_monitor(args, csv_file, summary)
    except KeyboardInterrupt:
        pass
    finally:
        if csv_file:
            csv_file.close()
    print(format_summary(summary))
    return 0


if __name__ == '__main__':
    sys.exit(main())
