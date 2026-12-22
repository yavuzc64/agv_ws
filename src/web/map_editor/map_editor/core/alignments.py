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

"""Kat hizalamalari: iki haritanin map cercevesi arasindaki rijit donusum (yalniz editor bilgisi).

Hizalama haritalarin origin'ine, piksellerine ve Nav2'nin okudugu dosyalara hic yazilmaz;
maps_dir/map_editor/config/alignments.yaml dosyasinda durur. Bir cift icin donusum, `b`
haritasinin cercevesindeki bir noktanin `a` cercevesindeki karsiligini verir:
x_a = cos(yaw) * x_b - sin(yaw) * y_b + x, y_a = sin(yaw) * x_b + cos(yaw) * y_b + y.
Cift her zaman siralidir (a < b); ters yonde verilen donusum cevrilerek saklanir.
Onceki degerler `history` listesinde saklanir, hicbir kayit silinmez (en fazla 20).
"""

from datetime import datetime, timezone
import hashlib
import math

from map_editor.core.map_files import write_yaml_atomic
from map_editor.core.store import MapStore, StoreError, validate_map_id
import yaml

ALIGNMENTS_NAME = 'alignments.yaml'
MAX_HISTORY = 20
METHODS = ('manual', 'point_pairs', 'refine', 'identity')
# Bir kat haritasi bina icinde yuzlerce metre olmaz; bunun disindaki oteleme hatadir.
MAX_TRANSLATION_M = 1000.0


def _now_iso() -> str:
    """Su anki UTC zamani ISO bicimiyle verir.

    Returns:
        Zaman damgasi.
    """
    return datetime.now(timezone.utc).replace(microsecond=0).isoformat()


def invert_transform(transform: list[float]) -> list[float]:
    """Rijit donusumun tersini verir.

    Args:
        transform: [x, y, yaw] (m, m, rad).

    Returns:
        Ters donusum [x, y, yaw].
    """
    x, y, yaw = transform
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return [-(cos_yaw * x + sin_yaw * y), -(-sin_yaw * x + cos_yaw * y), -yaw]


def _check_transform(value) -> list[float]:
    """Donusum degerini dogrular.

    Args:
        value: Istemcinin gonderdigi [x, y, yaw] listesi.

    Returns:
        Sayi listesi.

    Raises:
        StoreError: Bicim veya aralik hatali ise.
    """
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise StoreError('donusum [x, y, yaw] olmali')
    numbers = []
    for item in value:
        if isinstance(item, bool) or not isinstance(item, (int, float)) or not math.isfinite(item):
            raise StoreError('donusum sayilari sonlu olmali')
        numbers.append(float(item))
    if abs(numbers[0]) > MAX_TRANSLATION_M or abs(numbers[1]) > MAX_TRANSLATION_M:
        raise StoreError('oteleme %.0f m sinirini asiyor' % MAX_TRANSLATION_M)
    numbers[2] = math.atan2(math.sin(numbers[2]), math.cos(numbers[2]))
    return numbers


class AlignmentStore:
    """alignments.yaml dosyasini okuyup yazar."""

    def __init__(self, store: MapStore) -> None:
        """Depoyu harita deposuna baglar.

        Args:
            store: Harita deposu (config klasoru ve ham harita ozetleri icin).
        """
        self.store = store
        self.path = store.config_dir / ALIGNMENTS_NAME

    def _raw_hash(self, map_id: str) -> str:
        """Haritanin ham PGM dosyasinin sha256 ozetini verir.

        Args:
            map_id: Harita kimligi.

        Returns:
            Onaltilik ozet.
        """
        raw_pgm = self.store.raw_pgm_path(map_id)
        return hashlib.sha256(raw_pgm.read_bytes()).hexdigest()

    def _read(self) -> list[dict]:
        """Dosyadaki ciftleri okur; dosya yoksa bos liste verir.

        Returns:
            Cift sozlukleri.
        """
        if not self.path.is_file():
            return []
        data = yaml.safe_load(self.path.read_text(encoding='utf-8')) or {}
        return list(data.get('pairs', []))

    def list_pairs(self) -> list[dict]:
        """Tum ciftleri, ham harita degismisse `stale` isaretiyle verir.

        Returns:
            Cift sozlukleri (stale alanli).
        """
        pairs = []
        for pair in self._read():
            stale = True
            try:
                stale = (pair.get('raw_sha256_a') != self._raw_hash(pair['a'])
                         or pair.get('raw_sha256_b') != self._raw_hash(pair['b']))
            except (KeyError, StoreError, OSError):
                stale = True
            pairs.append({**pair, 'stale': stale})
        return pairs

    def save_pair(self, a_id: str, b_id: str, transform, method: str, rms_m=None) -> dict:
        """Bir cifti ekler veya gunceller; eski deger history'ye tasinir.

        Args:
            a_id: Hedef harita kimligi (donusum b -> a).
            b_id: Kaynak harita kimligi.
            transform: [x, y, yaw] (m, m, rad), b cercevesinden a cercevesine.
            method: manual, point_pairs, refine veya identity.
            rms_m: Eslesme hatasi [m] (bilinmiyorsa None).

        Returns:
            Kaydedilen cift.

        Raises:
            StoreError: Kimlikler, yontem veya donusum gecersizse.
        """
        validate_map_id(a_id)
        validate_map_id(b_id)
        if a_id == b_id:
            raise StoreError('bir harita kendisiyle hizalanamaz')
        if method not in METHODS:
            raise StoreError('gecersiz hizalama yontemi: %s' % method)
        numbers = _check_transform(transform)
        if rms_m is not None and (isinstance(rms_m, bool) or not isinstance(rms_m, (int, float))
                                  or not math.isfinite(rms_m) or rms_m < 0):
            raise StoreError('rms_m negatif olmayan sayi olmali')
        if a_id > b_id:
            a_id, b_id, numbers = b_id, a_id, invert_transform(numbers)
        record = {
            'a': a_id, 'b': b_id, 'transform': [round(v, 6) for v in numbers],
            'method': method, 'rms_m': None if rms_m is None else round(float(rms_m), 6),
            'created': _now_iso(),
            'raw_sha256_a': self._raw_hash(a_id), 'raw_sha256_b': self._raw_hash(b_id),
        }
        with self.store.write_lock:
            pairs = self._read()
            history = []
            kept = []
            for pair in pairs:
                if pair['a'] == a_id and pair['b'] == b_id:
                    keys = ('transform', 'method', 'rms_m', 'created')
                    previous = {key: pair[key] for key in keys if key in pair}
                    history = (pair.get('history') or []) + [previous]
                else:
                    kept.append(pair)
            record['history'] = history[-MAX_HISTORY:]
            kept.append(record)
            write_yaml_atomic(self.path, {'version': 1, 'pairs': kept})
        return {**record, 'stale': False}
