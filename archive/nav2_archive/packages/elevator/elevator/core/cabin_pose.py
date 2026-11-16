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

"""Kabin cercevesinde poz (ROS'suz): T_cabin_robot ve cikista harita pozu.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 6.2. Yolculuk boyunca robot kabinde
hareketsizdir ve kabin her katta ayni fiziksel kutudur:
  binista: T_cabin_robot = inv(T_mapA_cabin) * T_mapA_robot
  inista:  T_mapB_robot = T_mapB_cabin * T_cabin_robot * delta_odom(cikis)
Kabin icinde AMCL kullanilmaz; kestirim kabin etiketi + lidar + odom ile yapilir.
"""

from typing import Tuple

Pose = Tuple[float, float, float]


def compute_cabin_robot_pose(map_cabin: Pose, map_robot: Pose) -> Pose:
    """Robotun kabin cercevesindeki pozunu hesaplar.

    Args:
        map_cabin: Kabin merkezinin harita cercevesindeki pozu (x, y, yaw).
        map_robot: Robotun ayni haritadaki pozu.

    Returns:
        Robotun kabin cercevesindeki pozu.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    raise NotImplementedError


def compute_exit_map_pose(map_cabin: Pose, cabin_robot: Pose, odom_delta: Pose) -> Pose:
    """Hedef kat haritasinda robotun baslangic pozunu hesaplar.

    Args:
        map_cabin: Hedef katin kabin merkezi capasi.
        cabin_robot: Binisteki kabin cercevesi pozu.
        odom_delta: Cikis manevrasinin odom cercevesindeki gorece hareketi.

    Returns:
        Robotun hedef kat haritasindaki pozu.

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): kovaryans parametre (sahada ayarlanacak, analiz 6.2)
    raise NotImplementedError
