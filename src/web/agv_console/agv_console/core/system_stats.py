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

"""Robot bilgisayarinin CPU ve RAM kullanimi (/proc'tan, ek bagimlilik yok)."""

from typing import Optional, Tuple

CPU_FIELDS_WITH_IDLE = 5   # user nice system idle iowait


def parse_cpu_times(stat_text: str) -> Tuple[int, int]:
    """/proc/stat'in ilk satirindan (bos, toplam) sayac degerlerini okur.

    Args:
        stat_text: /proc/stat icerigi.

    Returns:
        (bosta gecen, toplam) sayaci.
    """
    fields = [int(value) for value in stat_text.splitlines()[0].split()[1:]]
    idle = fields[3] + (fields[4] if len(fields) >= CPU_FIELDS_WITH_IDLE else 0)
    return idle, sum(fields)


def cpu_percent(previous: Tuple[int, int], current: Tuple[int, int]) -> float:
    """Iki sayac okumasi arasindaki CPU kullanimini yuzde olarak hesaplar.

    Args:
        previous: Onceki (bosta, toplam).
        current: Simdiki (bosta, toplam).

    Returns:
        Yuzde (0-100); aralik bossa 0.
    """
    total = current[1] - previous[1]
    if total <= 0:
        return 0.0
    return 100.0 * (1.0 - (current[0] - previous[0]) / total)


def memory_percent(meminfo_text: str) -> float:
    """/proc/meminfo'dan kullanilan bellegi yuzde olarak hesaplar.

    Args:
        meminfo_text: /proc/meminfo icerigi.

    Returns:
        Yuzde (0-100); okunamazsa 0.
    """
    values = {}
    for line in meminfo_text.splitlines():
        name, _, rest = line.partition(':')
        if rest.split():
            values[name] = int(rest.split()[0])
    total = values.get('MemTotal', 0)
    if total <= 0:
        return 0.0
    return 100.0 * (1.0 - values.get('MemAvailable', total) / total)


class SystemStats:
    """CPU ve RAM kullanimini her cagrida bir onceki okumaya gore verir."""

    def __init__(self, stat_path: str = '/proc/stat', meminfo_path: str = '/proc/meminfo') -> None:
        """Dosya yollarini saklar; ilk okuma bir sonraki cagriya referans olur.

        Args:
            stat_path: CPU sayaclari dosyasi.
            meminfo_path: Bellek bilgisi dosyasi.
        """
        self._stat_path = stat_path
        self._meminfo_path = meminfo_path
        self._previous: Optional[Tuple[int, int]] = None

    def read(self) -> dict:
        """CPU ve RAM yuzdesini okur.

        Returns:
            {'cpu_percent': ..., 'memory_percent': ...}; dosyalar okunamazsa None degerler.
        """
        try:
            with open(self._stat_path) as handle:
                current = parse_cpu_times(handle.read())
            with open(self._meminfo_path) as handle:
                memory = memory_percent(handle.read())
        except (OSError, ValueError, IndexError):
            return {'cpu_percent': None, 'memory_percent': None}
        cpu = cpu_percent(self._previous, current) if self._previous else 0.0
        self._previous = current
        return {'cpu_percent': round(cpu, 1), 'memory_percent': round(memory, 1)}
