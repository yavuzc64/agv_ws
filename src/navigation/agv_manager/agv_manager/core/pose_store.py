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

"""Son oturmus AMCL pozunun kat basina dosyada saklanmasi (ROS'suz).

Dosyada her kat icin YALNIZ son poz tutulur; yeni kayit eskisinin ustune yazilir, dosya buyumez.
Her yazimda max_age_s'den eski katlar silinir. Cok katli binada asansor gorevi kati degistirince
o katin son pozu ayri kalir.

Bicim (JSON):
    {"version": 1, "floors": {"<kat>": {"map_file": ..., "x_m": ..., "y_m": ...,
                                        "yaw_rad": ..., "stamp_s": ...}}}
"""

from dataclasses import asdict, dataclass
import json
import os
from typing import Dict, Optional

FORMAT_VERSION = 1


@dataclass
class SavedPose:
    """Bir katin kayitli pozu.

    Attributes:
        map_file: Pozun ait oldugu harita anahtari (harita kimligi@paket ozeti; JSON anahtari
            eski kayitlarla uyum icin map_file kalir).
        x_m: map cercevesinde x [m].
        y_m: map cercevesinde y [m].
        yaw_rad: map cercevesinde yon [rad].
        stamp_s: Kayit ani, duvar saati (time.time) [s].
    """

    map_file: str
    x_m: float
    y_m: float
    yaw_rad: float
    stamp_s: float


def _read_floors(path: str) -> Dict[str, SavedPose]:
    """Dosyadaki tum katlari okur; bozuk kayitlar atlanir.

    Args:
        path: Dosya yolu.

    Returns:
        Kat -> poz; dosya yoksa ya da bozuksa bos.
    """
    try:
        with open(path) as handle:
            data = json.load(handle)
        entries = data['floors'].items()
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return {}
    floors = {}
    for floor, entry in entries:
        try:
            floors[str(floor)] = SavedPose(
                str(entry['map_file']), float(entry['x_m']), float(entry['y_m']),
                float(entry['yaw_rad']), float(entry['stamp_s']))
        except (KeyError, TypeError, ValueError):
            continue
    return floors


def save_pose(path: str, floor: str, pose: SavedPose, max_age_s: float) -> None:
    """Katin pozunu yazar, suresi gecmis katlari siler; yarim kalan yazim eski kaydi bozmaz.

    Args:
        path: Dosya yolu.
        floor: Kat adi.
        pose: Poz; stamp_s su an kabul edilir.
        max_age_s: Bundan eski katlar silinir [s]; 0 ya da negatif ise silme yapilmaz.
    """
    floors = _read_floors(path)
    if max_age_s > 0.0:
        floors = {name: entry for name, entry in floors.items()
                  if pose.stamp_s - entry.stamp_s <= max_age_s}
    floors[floor] = pose
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    temporary = path + '.tmp'
    with open(temporary, 'w') as handle:
        json.dump({'version': FORMAT_VERSION,
                   'floors': {name: asdict(entry) for name, entry in floors.items()}}, handle)
    os.replace(temporary, path)


def load_pose(path: str, floor: str) -> Optional[SavedPose]:
    """Katin kayitli pozunu okur.

    Args:
        path: Dosya yolu.
        floor: Kat adi.

    Returns:
        Poz; dosya, kat ya da kayit yoksa None.
    """
    return _read_floors(path).get(floor)


def is_restorable(pose: Optional[SavedPose], map_file: str, now_s: float,
                  max_age_s: float) -> bool:
    """Kayitli poz yasina ve haritasina gore geri yuklenebilir mi (haritaya uyum ayrica bakilir).

    Args:
        pose: Kayitli poz (None olabilir).
        map_file: Su an yuklu harita anahtari.
        now_s: Duvar saati [s].
        max_age_s: Kaydin en fazla yasi [s]; 0 ya da negatif ise geri yukleme kapali.

    Returns:
        Ayni harita ve yeterince yeniyse True.
    """
    if pose is None or max_age_s <= 0.0:
        return False
    return pose.map_file == map_file and 0.0 <= now_s - pose.stamp_s <= max_age_s
