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

"""Karar gunlugu ve son kurtarmalar (ROS'suz): sinirli bellek ve kalici dosya.

Arayuz icin tutulur; gunluk yalnizca bellektedir, son kurtarmalar JSON dosyasinda kalir ve
yeniden baslatmada geri yuklenir. Kaynak: docs/CustomNav/PLAN.md Faz 20.
"""

from collections import deque
from dataclasses import asdict, dataclass
import json
import os
from typing import Deque, List, Optional

MAX_DECISIONS = 50
MAX_RECOVERIES = 3
HISTORY_VERSION = 1


@dataclass
class DecisionEntry:
    """Bir karar kaydi.

    Attributes:
        stamp_s: Duvar saati (time.time) [s].
        category: mode, task, group, field_mode, recovery, map.
        text: Insan okur aciklama.
    """

    stamp_s: float
    category: str
    text: str


@dataclass
class RecoveryEntry:
    """Bir kurtarmanin kaydi.

    Attributes:
        stamp_s: Duvar saati (time.time) [s].
        reason: Kurtarma nedeni.
        source: task ya da operator.
        map_id: Kurtarma anindaki harita.
        floor: Kurtarma anindaki kat.
        x_m: map cercevesinde x [m]; bilinmiyorsa None.
        y_m: map cercevesinde y [m]; bilinmiyorsa None.
        yaw_rad: map cercevesinde yon [rad]; bilinmiyorsa None.
    """

    stamp_s: float
    reason: str
    source: str
    map_id: str
    floor: str
    x_m: Optional[float] = None
    y_m: Optional[float] = None
    yaw_rad: Optional[float] = None


class DecisionLog:
    """Son MAX_DECISIONS karari tutan halka bellek."""

    def __init__(self, capacity: int = MAX_DECISIONS) -> None:
        """Bos gunluk olusturur.

        Args:
            capacity: En fazla tutulacak karar sayisi.
        """
        self._entries: Deque[DecisionEntry] = deque(maxlen=capacity)

    def add(self, stamp_s: float, category: str, text: str) -> DecisionEntry:
        """Karari ekler.

        Args:
            stamp_s: Duvar saati [s].
            category: Karar turu.
            text: Aciklama.

        Returns:
            Eklenen kayit.
        """
        entry = DecisionEntry(stamp_s, category, text)
        self._entries.append(entry)
        return entry

    def entries(self) -> List[DecisionEntry]:
        """Kayitlari eskiden yeniye dondurur.

        Returns:
            Kayit listesi.
        """
        return list(self._entries)


class RecoveryHistory:
    """Son MAX_RECOVERIES kurtarmayi dosyada saklar; en yenisi basta."""

    def __init__(self, path: str, capacity: int = MAX_RECOVERIES) -> None:
        """Dosyadan yukler; dosya yoksa ya da bozuksa bos baslar.

        Args:
            path: JSON dosya yolu.
            capacity: En fazla tutulacak kayit sayisi.
        """
        self._path = path
        self._capacity = capacity
        self._entries: List[RecoveryEntry] = self._load()

    def add(self, entry: RecoveryEntry) -> None:
        """Kaydi basa ekler, fazlayi atar ve dosyaya yazar.

        Args:
            entry: Yeni kurtarma kaydi.

        Raises:
            OSError: Dosya yazilamazsa (bellekteki liste yine guncellenmistir).
        """
        self._entries = ([entry] + self._entries)[:self._capacity]
        self._save()

    def entries(self) -> List[RecoveryEntry]:
        """Kayitlari yeniden eskiye dondurur.

        Returns:
            Kayit listesi.
        """
        return list(self._entries)

    def _load(self) -> List[RecoveryEntry]:
        """Dosyadaki kayitlari okur; bozuk kayitlar atlanir.

        Returns:
            Kayit listesi (yeniden eskiye).
        """
        try:
            with open(self._path) as handle:
                records = json.load(handle)['records']
            return [RecoveryEntry(**record) for record in records][:self._capacity]
        except (OSError, ValueError, KeyError, TypeError):
            return []

    def _save(self) -> None:
        """Kayitlari atomik olarak yazar."""
        directory = os.path.dirname(self._path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        temporary = self._path + '.tmp'
        with open(temporary, 'w') as handle:
            json.dump({'version': HISTORY_VERSION,
                       'records': [asdict(entry) for entry in self._entries]}, handle)
        os.replace(temporary, self._path)
