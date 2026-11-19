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

"""Teker verisi kesilince duruslu tutma karari ve sifir hiz kovaryansi (ROS'suz)."""

from typing import List

TWIST_COVARIANCE_SIZE = 36
"""6x6 twist kovaryansinin eleman sayisi."""

FORWARD_INDEX, LATERAL_INDEX, YAW_RATE_INDEX = 0, 7, 35
"""Kovaryansta vx, vy ve wz kosegen indeksleri."""


class StandstillHold:
    """Teker verisi stale_timeout_s boyunca gelmezse aracin durdugunu varsayar.

    E-stop motoru ve surucuyu birlikte keser; arac fiziksel olarak durur ama EKF son hiz
    tahminiyle ilerlemeye devam eder. Bu sinif ne zaman sifir hiz yayinlanacagina karar verir.
    """

    def __init__(self, stale_timeout_s: float, now_s: float) -> None:
        """Karar vericiyi kurar; acilista veri hic gelmese de sure buradan sayilir.

        Args:
            stale_timeout_s: Teker verisi bu kadar gelmezse tutma baslar [s].
            now_s: Tekduze saat [s].
        """
        self.stale_timeout_s = stale_timeout_s
        self._last_odom_s = now_s

    def on_odom(self, now_s: float) -> None:
        """Teker verisi geldi.

        Args:
            now_s: Tekduze saat [s].
        """
        self._last_odom_s = now_s

    def is_holding(self, now_s: float) -> bool:
        """Sifir hiz yayinlanmali mi.

        Args:
            now_s: Tekduze saat [s].

        Returns:
            Veri bayatsa True.
        """
        return now_s - self._last_odom_s > self.stale_timeout_s


def zero_twist_covariance(forward_variance: float, yaw_rate_variance: float,
                          other_variance: float) -> List[float]:
    """Sifir hiz olcumu icin kosegen twist kovaryansi kurar.

    Args:
        forward_variance: vx varyansi [m^2/s^2]; dar tutulur ki EKF hizi sifira ceksin.
        yaw_rate_variance: wz varyansi [rad^2/s^2]; jiroskobun bias'ini bastirir.
        other_variance: Diger kosegen elemanlari (EKF bunlari kullanmaz).

    Returns:
        36 elemanli liste.
    """
    covariance = [0.0] * TWIST_COVARIANCE_SIZE
    for index in range(0, TWIST_COVARIANCE_SIZE, 7):
        covariance[index] = other_variance
    covariance[FORWARD_INDEX] = forward_variance
    covariance[LATERAL_INDEX] = forward_variance
    covariance[YAW_RATE_INDEX] = yaw_rate_variance
    return covariance
