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

"""Son oturmus AMCL pozunun dosyada saklanmasi (ROS'suz).

Navigasyon grubu ya da manager yeniden baslayinca AMCL pozunu kaybeder. Kayitli poz ayni harita
icin ve yeterince yeniyse geri yuklenir. Robot kapaliyken itildiyse poz yanlistir; bu yuzden
yas siniri vardir ve geri yukleme operatore bildirilir.
"""

from dataclasses import asdict, dataclass
import json
import os
from typing import Optional


@dataclass
class SavedPose:
    """Kayitli poz.

    Attributes:
        map_file: Pozun ait oldugu harita .yaml yolu.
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


def save_pose(path: str, pose: SavedPose) -> None:
    """Pozu dosyaya yazar; yarim kalan yazim eski kaydi bozmaz.

    Args:
        path: Dosya yolu.
        pose: Poz.
    """
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    temporary = path + '.tmp'
    with open(temporary, 'w') as handle:
        json.dump(asdict(pose), handle)
    os.replace(temporary, path)


def load_pose(path: str) -> Optional[SavedPose]:
    """Kayitli pozu okur.

    Args:
        path: Dosya yolu.

    Returns:
        Poz; dosya yoksa ya da bozuksa None.
    """
    try:
        with open(path) as handle:
            data = json.load(handle)
        return SavedPose(str(data['map_file']), float(data['x_m']), float(data['y_m']),
                         float(data['yaw_rad']), float(data['stamp_s']))
    except (OSError, ValueError, KeyError, TypeError):
        return None


def is_restorable(pose: Optional[SavedPose], map_file: str, now_s: float,
                  max_age_s: float) -> bool:
    """Kayitli poz geri yuklenebilir mi.

    Args:
        pose: Kayitli poz (None olabilir).
        map_file: Su an yuklu harita .yaml yolu.
        now_s: Duvar saati [s].
        max_age_s: Kaydin en fazla yasi [s]; 0 ya da negatif ise geri yukleme kapali.

    Returns:
        Ayni harita ve yeterince yeniyse True.
    """
    if pose is None or max_age_s <= 0.0:
        return False
    same_map = os.path.realpath(pose.map_file) == os.path.realpath(map_file)
    return same_map and 0.0 <= now_s - pose.stamp_s <= max_age_s
