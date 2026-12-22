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

"""Vektor donusumleri (saf mantik, ROS yok): jiroskop olcumunu base_link eksenine cevirir.

Jiroskop kameranin optik cercevesinde olcer (z ileri, y asagi). Yaw hizi ise base_link'in z
ekseni (yukari) etrafindadir. TF'ten gelen kuaterniyon vektoru kaynak cerceveden hedef cerceveye
dondurur; yaw hizi donmus vektorun z bileseni olur.
"""

import math
from typing import Tuple

Vector = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]


def _cross(a: Vector, b: Vector) -> Vector:
    """Iki vektorun vektorel carpimi."""
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def rotate_by_quaternion(q: Quaternion, v: Vector) -> Vector:
    """Vektoru birim kuaterniyonla dondurur.

    Args:
        q: Kuaterniyon (x, y, z, w); normlanmamissa normlanir.
        v: Kaynak cercevede vektor.

    Returns:
        Hedef cercevede vektor (R(q) * v).

    Raises:
        ValueError: Kuaterniyonun normu sifirsa.
    """
    norm = math.sqrt(sum(c * c for c in q))
    if norm == 0.0:
        raise ValueError('zero-length quaternion')
    x, y, z, w = (c / norm for c in q)
    u = (x, y, z)
    # Rodrigues: v' = v + 2w (u x v) + 2 u x (u x v).
    t = _cross(u, v)
    t = (2.0 * t[0], 2.0 * t[1], 2.0 * t[2])
    s = _cross(u, t)
    return (v[0] + w * t[0] + s[0], v[1] + w * t[1] + s[1], v[2] + w * t[2] + s[2])


def yaw_rate_in_target(gyro: Vector, q: Quaternion) -> float:
    """Kaynak cercevede olculen aci hizinin hedef cercevenin z ekseni etrafindaki bileseni.

    Args:
        gyro: Kaynak cercevede (x, y, z) aci hizi [rad/s].
        q: Kaynak cerceveden hedef cerceveye donduren kuaterniyon (x, y, z, w).

    Returns:
        Hedef cercevenin z ekseni (base_link icin yaw) etrafinda aci hizi [rad/s].
    """
    return rotate_by_quaternion(q, gyro)[2]
