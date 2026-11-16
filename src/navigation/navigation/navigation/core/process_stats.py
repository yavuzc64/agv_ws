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

"""Surec basina CPU ve bellek olcumu (ROS'suz): /proc dosyalarini ayristirir.

Kaynak: archive/nav2_archive/docs/TEK_KAT_YOL_HARITASI.md S1 madde 2.7 ve 3.
CPU yuzdesi, iki olcum arasindaki
utime+stime jiffy farkinin gecen sure ve CLK_TCK'ya bolunmesidir; 100 yuzde bir cekirdegin tamami
demektir. Bellek olarak RSS (fiziksel RAM'de duran sayfalar) okunur; VSZ (ayrilan sanal alan) RAM
kullanimini gostermez ve bu yuzden kullanilmaz.
"""

from dataclasses import dataclass
import os
from typing import Dict, List, Optional, Sequence, Tuple

# 'bag record' basta: kayitcinin komut satirinda konu adlari (/amcl_pose, /scan) gecer ve ilk
# eslesen etiket kazanir; basta olmazsa kayitci 'amcl' sayilir.
DEFAULT_PATTERNS = (
    'bag record', 'amcl', 'controller_server', 'planner_server', 'bt_navigator', 'behavior_server',
    'map_server', 'realsense2_camera_node', 'urg_node', 'pointcloud_to_laserscan',
    'ekf_node', 'roboteq', 'udp_teleop',
)
SYSTEM_LABEL = 'SYSTEM'

# /proc/<pid>/stat'ta komut adi parantez icindedir ve bosluk icerebilir; son ')' sonrasi alanlar
# state ile baslar (stat alan 3), bu yuzden alan numarasindan 3 cikarilir.
_STAT_UTIME_INDEX = 14 - 3
_STAT_STIME_INDEX = 15 - 3
_STATM_RESIDENT_INDEX = 1
_PROC_STAT_CPU_FIELDS = 8   # user nice system idle iowait irq softirq steal; guest zaten user'da
_PROC_STAT_IDLE_INDEXES = (3, 4)   # idle ve iowait bos sayilir


@dataclass
class ProcessSnapshot:
    """Bir surecin tek olcumu.

    Attributes:
        pid: Surec numarasi.
        label: Eslesen desen (ornegin 'amcl').
        cpu_jiffies: Toplam utime + stime [jiffy].
        rss_bytes: Fiziksel bellek [bayt].
    """

    pid: int
    label: str
    cpu_jiffies: int
    rss_bytes: int


@dataclass
class LabelUsage:
    """Bir etiketin (ayni desene uyan tum surecler) bir araliktaki kullanimi.

    Attributes:
        cpu_percent: CPU [yuzde]; 100 bir cekirdegin tamami.
        rss_bytes: Surecler toplami fiziksel bellek [bayt].
        process_count: Surec sayisi.
    """

    cpu_percent: float
    rss_bytes: int
    process_count: int


def parse_cpu_jiffies(stat_text: str) -> int:
    """/proc/<pid>/stat metninden utime + stime toplamini okur.

    Args:
        stat_text: /proc/<pid>/stat dosya icerigi.

    Returns:
        Toplam islemci suresi [jiffy].
    """
    fields = stat_text[stat_text.rindex(')') + 2:].split()
    return int(fields[_STAT_UTIME_INDEX]) + int(fields[_STAT_STIME_INDEX])


def parse_rss_bytes(statm_text: str, page_size_bytes: int) -> int:
    """/proc/<pid>/statm metninden RSS'i bayt olarak okur.

    Args:
        statm_text: /proc/<pid>/statm dosya icerigi.
        page_size_bytes: Bellek sayfa boyutu [bayt].

    Returns:
        Fiziksel bellekteki sayfalarin boyutu [bayt].
    """
    return int(statm_text.split()[_STATM_RESIDENT_INDEX]) * page_size_bytes


def parse_system_jiffies(proc_stat_text: str) -> Tuple[int, int]:
    """/proc/stat'in ilk satirindan (mesgul, toplam) jiffy sayilarini okur.

    Args:
        proc_stat_text: /proc/stat dosya icerigi.

    Returns:
        Tum cekirdeklerin mesgul ve toplam suresi [jiffy].
    """
    first_line = proc_stat_text.splitlines()[0].split()
    values = [int(v) for v in first_line[1:1 + _PROC_STAT_CPU_FIELDS]]
    total = sum(values)
    idle = sum(values[i] for i in _PROC_STAT_IDLE_INDEXES)
    return total - idle, total


def parse_used_memory_bytes(meminfo_text: str) -> int:
    """/proc/meminfo'dan kullanilan bellegi (MemTotal - MemAvailable) bayt olarak okur.

    Args:
        meminfo_text: /proc/meminfo dosya icerigi.

    Returns:
        Kullanilan bellek [bayt].
    """
    values_kb: Dict[str, int] = {}
    for line in meminfo_text.splitlines():
        name, _, rest = line.partition(':')
        if name in ('MemTotal', 'MemAvailable'):
            values_kb[name] = int(rest.split()[0])
    return (values_kb['MemTotal'] - values_kb['MemAvailable']) * 1024


def system_cpu_percent(
        previous: Tuple[int, int], current: Tuple[int, int]) -> float:
    """Iki sistem olcumu arasinda tum cekirdeklerin ortalama dolulugunu hesaplar.

    Args:
        previous: Onceki (mesgul, toplam) jiffy.
        current: Simdiki (mesgul, toplam) jiffy.

    Returns:
        Yuzde, 0 ile 100 arasi (100 = tum cekirdekler dolu).
    """
    total_delta = current[1] - previous[1]
    if total_delta <= 0:
        return 0.0
    return 100.0 * (current[0] - previous[0]) / total_delta


def _read_text(path: str) -> Optional[str]:
    """Dosyayi okur; surec arada oldugu icin dosya yoksa None doner."""
    try:
        with open(path, encoding='utf-8', errors='replace') as handle:
            return handle.read()
    except OSError:
        return None


def _read_cmdline(proc_root: str, pid: int) -> Optional[str]:
    """Surecin komut satirini bosluklu tek metin olarak okur; yoksa None."""
    try:
        with open(os.path.join(proc_root, str(pid), 'cmdline'), 'rb') as handle:
            raw = handle.read()
    except OSError:
        return None
    return raw.replace(b'\0', b' ').decode('utf-8', errors='replace').strip()


def _match_label(cmdline: str, patterns: Sequence[str]) -> Optional[str]:
    """Komut satirini iceren ilk deseni doner; yoksa None."""
    for pattern in patterns:
        if pattern in cmdline:
            return pattern
    return None


def _snapshot_process(
        proc_root: str, pid: int, label: str, page_size_bytes: int) -> Optional[ProcessSnapshot]:
    """Bir surecin olcumunu alir; okuma sirasinda surec bittiyse None doner."""
    stat_text = _read_text(os.path.join(proc_root, str(pid), 'stat'))
    statm_text = _read_text(os.path.join(proc_root, str(pid), 'statm'))
    if stat_text is None or statm_text is None:
        return None
    return ProcessSnapshot(
        pid=pid, label=label, cpu_jiffies=parse_cpu_jiffies(stat_text),
        rss_bytes=parse_rss_bytes(statm_text, page_size_bytes))


def take_snapshots(
        patterns: Sequence[str], page_size_bytes: int, proc_root: str = '/proc',
        exclude_pid: int = -1) -> Dict[int, ProcessSnapshot]:
    """Komut satiri desenlerden birini iceren tum surecleri olcer.

    Args:
        patterns: Komut satirinda aranan metinler; ilk eslesen etiket olur.
        page_size_bytes: Bellek sayfa boyutu [bayt].
        proc_root: /proc dizini (testte sahte dizin verilir).
        exclude_pid: Sayilmayacak surec (olcen betigin kendisi).

    Returns:
        pid -> olcum sozlugu.
    """
    snapshots: Dict[int, ProcessSnapshot] = {}
    for entry in os.listdir(proc_root):
        if not entry.isdigit() or int(entry) == exclude_pid:
            continue
        pid = int(entry)
        cmdline = _read_cmdline(proc_root, pid)
        label = _match_label(cmdline, patterns) if cmdline else None
        snapshot = _snapshot_process(proc_root, pid, label, page_size_bytes) if label else None
        if snapshot is not None:
            snapshots[pid] = snapshot
    return snapshots


def compute_label_usage(
        previous: Dict[int, ProcessSnapshot], current: Dict[int, ProcessSnapshot],
        interval_s: float, clk_tck: int) -> Dict[str, LabelUsage]:
    """Iki olcum arasindaki CPU ve bellek kullanimini etikete gore toplar.

    Yeni baslayan surecin onceki olcumu yoktur; CPU'su bu aralikta 0 sayilir, bellegi sayilir.

    Args:
        previous: Onceki olcum.
        current: Simdiki olcum.
        interval_s: Iki olcum arasindaki sure [s].
        clk_tck: Saniyedeki jiffy sayisi (os.sysconf SC_CLK_TCK).

    Returns:
        Etiket -> kullanim sozlugu.
    """
    usage: Dict[str, LabelUsage] = {}
    for pid, snap in current.items():
        entry = usage.setdefault(snap.label, LabelUsage(0.0, 0, 0))
        before = previous.get(pid)
        if before is not None and interval_s > 0.0:
            delta = max(snap.cpu_jiffies - before.cpu_jiffies, 0)
            entry.cpu_percent += 100.0 * delta / (clk_tck * interval_s)
        entry.rss_bytes += snap.rss_bytes
        entry.process_count += 1
    return usage


@dataclass
class _Accumulator:
    """Bir etiketin tum araliklar boyunca toplami (ozet icin)."""

    cpu_sum: float = 0.0
    cpu_peak: float = 0.0
    rss_first: int = 0
    rss_peak: int = 0
    rss_last: int = 0
    count: int = 0


class UsageSummary:
    """Olcum boyunca etiket basina ortalama ve tepe degerleri biriktirir."""

    def __init__(self) -> None:
        """Bos ozet olusturur."""
        self._items: Dict[str, _Accumulator] = {}

    def add(self, label: str, cpu_percent: float, rss_bytes: int) -> None:
        """Bir aralik olcumunu ekler.

        Args:
            label: Etiket (SYSTEM dahil).
            cpu_percent: Aralik CPU'su [yuzde].
            rss_bytes: Aralik sonu bellegi [bayt].
        """
        item = self._items.setdefault(label, _Accumulator())
        if item.count == 0:
            item.rss_first = rss_bytes
        item.cpu_sum += cpu_percent
        item.cpu_peak = max(item.cpu_peak, cpu_percent)
        item.rss_peak = max(item.rss_peak, rss_bytes)
        item.rss_last = rss_bytes
        item.count += 1

    def rows(self) -> List[Tuple[str, float, float, int, int, int]]:
        """Ozet satirlarini doner.

        Returns:
            (etiket, ortalama CPU, tepe CPU, ilk RSS, tepe RSS, son RSS) listesi; RSS bayt.
        """
        return [
            (label, item.cpu_sum / item.count, item.cpu_peak,
             item.rss_first, item.rss_peak, item.rss_last)
            for label, item in sorted(self._items.items()) if item.count > 0]
