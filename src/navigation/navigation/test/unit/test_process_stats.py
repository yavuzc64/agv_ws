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

"""process_stats ve resource_monitor icin birim testleri (sahte /proc dizini ile)."""

from pathlib import Path

from navigation.core.process_stats import (
    compute_label_usage, DEFAULT_PATTERNS, parse_cpu_jiffies, parse_rss_bytes,
    parse_system_jiffies, parse_used_memory_bytes, ProcessSnapshot, system_cpu_percent,
    take_snapshots, UsageSummary)
from navigation.tools.resource_monitor import build_parser, format_summary, format_table

PAGE_SIZE = 4096
# Komut adinda bosluk ve parantez var; ayristirma son ')' sonrasina bakmali.
STAT_LINE = ('42 (my (odd) proc) S 1 42 42 0 -1 4194560 100 0 0 0 '
             '300 200 0 0 20 0 1 0 5000 1000000 250 18446744073709551615')


def _make_process(root: Path, pid: int, cmdline: str, jiffies: int, rss_pages: int) -> None:
    """Sahte /proc/<pid> dizini olusturur."""
    directory = root / str(pid)
    directory.mkdir()
    (directory / 'cmdline').write_bytes(cmdline.replace(' ', '\0').encode())
    (directory / 'stat').write_text(
        f'{pid} (node) S 1 {pid} {pid} 0 -1 0 0 0 0 0 {jiffies} 0 0 0 20 0 1 0 1 1 1 1')
    (directory / 'statm').write_text(f'1000 {rss_pages} 10 1 0 0 0')


def test_parse_cpu_jiffies_handles_parentheses_in_name() -> None:
    """Komut adindaki parantez ve bosluk utime+stime okumasini bozmaz."""
    assert parse_cpu_jiffies(STAT_LINE) == 500


def test_parse_rss_bytes_uses_resident_pages() -> None:
    """RSS statm'in ikinci alani ile sayfa boyutunun carpimidir."""
    assert parse_rss_bytes('1000 250 10 1 0 0 0', PAGE_SIZE) == 250 * PAGE_SIZE


def test_system_cpu_percent_ignores_idle_and_iowait() -> None:
    """Mesgul oran idle ve iowait cikarilarak bulunur."""
    first = parse_system_jiffies('cpu  100 0 100 700 100 0 0 0 0 0\ncpu0 1 1 1 1 1 0 0 0 0 0')
    second = parse_system_jiffies('cpu  200 0 200 1400 200 0 0 0 0 0')
    assert first == (200, 1000)
    assert system_cpu_percent(first, second) == 20.0


def test_parse_used_memory_is_total_minus_available() -> None:
    """Kullanilan bellek MemTotal - MemAvailable'dir (kB -> bayt)."""
    text = 'MemTotal:  8000 kB\nMemFree: 10 kB\nMemAvailable:  3000 kB\n'
    assert parse_used_memory_bytes(text) == 5000 * 1024


def test_take_snapshots_matches_patterns_and_skips_excluded(tmp_path: Path) -> None:
    """Yalniz desene uyan ve haric tutulmayan surecler olculur."""
    _make_process(tmp_path, 10, '/opt/ros/lib/nav2_amcl/amcl --ros-args', 100, 50)
    _make_process(tmp_path, 11, 'python3 baska_is.py', 100, 50)
    _make_process(tmp_path, 12, '/opt/ros/lib/nav2_amcl/amcl --ros-args', 100, 50)
    (tmp_path / 'cpuinfo').write_text('x')
    snaps = take_snapshots(['amcl'], PAGE_SIZE, str(tmp_path), exclude_pid=12)
    assert list(snaps) == [10]
    assert snaps[10].label == 'amcl'
    assert snaps[10].rss_bytes == 50 * PAGE_SIZE


def test_take_snapshots_survives_process_that_vanished(tmp_path: Path) -> None:
    """Dosyasi olmayan (arada biten) surec atlanir, hata verilmez."""
    _make_process(tmp_path, 10, 'amcl', 100, 50)
    (tmp_path / '10' / 'stat').unlink()
    assert take_snapshots(['amcl'], PAGE_SIZE, str(tmp_path)) == {}


def test_compute_label_usage_cpu_and_new_process() -> None:
    """CPU jiffy farkindan hesaplanir; yeni surecin CPU'su 0, bellegi sayilir."""
    previous = {1: ProcessSnapshot(1, 'amcl', 100, 1000)}
    current = {1: ProcessSnapshot(1, 'amcl', 150, 2000),
               2: ProcessSnapshot(2, 'amcl', 999, 3000)}
    usage = compute_label_usage(previous, current, interval_s=2.0, clk_tck=100)
    assert usage['amcl'].cpu_percent == 25.0
    assert usage['amcl'].rss_bytes == 5000
    assert usage['amcl'].process_count == 2


def test_usage_summary_tracks_mean_peak_and_rss_growth() -> None:
    """Ozet ortalama, tepe ve ilk/son RSS'i tutar."""
    summary = UsageSummary()
    summary.add('amcl', 10.0, 100)
    summary.add('amcl', 30.0, 300)
    summary.add('amcl', 20.0, 200)
    assert summary.rows() == [('amcl', 20.0, 30.0, 100, 300, 200)]


def test_formatters_produce_text_with_labels() -> None:
    """Tablo ve ozet metinleri etiketleri icerir; varsayilan arguman gecerlidir."""
    usage = compute_label_usage(
        {}, {1: ProcessSnapshot(1, 'amcl', 0, 1048576)}, 1.0, 100)
    summary = UsageSummary()
    summary.add('amcl', 5.0, 1048576)
    assert 'amcl' in format_table(2.0, 12.5, 2 * 1048576, usage, 4)
    assert 'amcl' in format_summary(summary)
    assert build_parser().parse_args([]).interval == 2.0


def test_recorder_with_topic_names_is_not_counted_as_amcl(tmp_path: Path) -> None:
    """Kayitcinin komut satirindaki /amcl_pose konusu onu amcl etiketine sokmaz."""
    _make_process(tmp_path, 20, 'python3 ros2 bag record --topics /scan /amcl_pose', 100, 50)
    _make_process(tmp_path, 21, '/opt/ros/lib/nav2_amcl/amcl --ros-args', 100, 50)
    snaps = take_snapshots(DEFAULT_PATTERNS, PAGE_SIZE, str(tmp_path))
    assert snaps[20].label == 'bag record' and snaps[21].label == 'amcl'
