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

"""Cizgi takibi kontrol yasasi (ROS'suz): kapi cercevesinde giris ve cikis.

Kaynak: docs/COK_KATLI_NAVIGASYON_ANALIZI.md Bolum 8.3. Robot yanal kayamaz; yanal hata y ve yon
hatasi theta uzerinden: theta_ref = -atan(k_y * y), omega = k_theta * (theta_ref - theta),
v = v_cabin * olcek(on bosluk), v >= 0 (G9). Kazanc ve hizlar parametredir [BILINMIYOR].
"""

from typing import Tuple


def compute_line_follow_command(
        lateral_error_m: float, heading_error_rad: float, front_clearance_m: float
) -> Tuple[float, float]:
    """Kapi cizgisini izleyen hiz komutunu hesaplar.

    Args:
        lateral_error_m: Kapi cercevesinde yanal hata.
        heading_error_rad: Kapi cercevesinde yon hatasi.
        front_clearance_m: Onde olculen bosluk.

    Returns:
        (dogrusal hiz [m/s] >= 0, yaw hizi [rad/s]).

    Raises:
        NotImplementedError: Henuz yazilmadi.
    """
    # TODO(yavuz): kazanc ve hizlari config/elevator.yaml'dan al; v >= 0 kosulunu testle kilitle
    raise NotImplementedError
