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

"""Bina modeli (ROS'suz): katlar, adresler (waypoint), asansor capalari ve yukleyici.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 4 ve 5. Waypoint dosyasi haritanin map_id'sine
baglidir: kat yeniden haritalanirsa orijin degisir ve waypoint'ler gecersiz sayilir (sessizce
kullanilmaz).
"""

from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

Point = Tuple[float, float]


@dataclass(frozen=True)
class Pose2D:
    """Duzlemde poz."""

    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class ElevatorAnchor:
    """Bir katta asansorun harita cercevesindeki capalari."""

    lobby_pose: Pose2D
    cabin_center: Pose2D
    door_line: Tuple[Point, Point]
    lobby_tag_poses: Dict[int, Pose2D] = field(default_factory=dict)


@dataclass(frozen=True)
class Floor:
    """Tek katin haritasi, adresleri ve asansor capalari."""

    name: str
    map_yaml_path: str
    map_id: Optional[str]  # cerceve kimligi; orijin degisirse degisir, waypoint'ler gecersiz olur
    map_revision: Optional[str]  # icerik ozeti; ayni cercevede piksel guncellemesi
    keepout_yaml_path: Optional[str]
    waypoints: Dict[str, Pose2D]
    elevators: Dict[str, ElevatorAnchor]


@dataclass(frozen=True)
class Building:
    """Tum katlar."""

    name: str
    floors: Dict[str, Floor]


def load_building(path: str) -> Building:
    """Bina modelini YAML dosyasindan okur ve dosya/map_id tutarliligini dogrular.

    Args:
        path: building.yaml yolu.

    Returns:
        Dogrulanmis bina modeli.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): harita dosyasi var mi, okunuyor mu, map_id uyusuyor mu (PLAN durumu dogrulamasi)
    raise NotImplementedError
