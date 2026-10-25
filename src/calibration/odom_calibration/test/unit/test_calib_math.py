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

"""calib_math saf formullerinin birim testleri."""

import math

from odom_calibration import calib_math as cm
import pytest


def test_wrap_and_unwrap() -> None:
    """Aci sarma ve acma (unwrap) beklenen degerleri verir."""
    wrapped = cm.wrap_angle(3 * math.pi)
    assert wrapped == pytest.approx(math.pi) or wrapped == pytest.approx(-math.pi)
    assert cm.wrap_angle(0.1 + 2 * math.pi) == pytest.approx(0.1)
    # continuing across the +-pi seam keeps growing
    u = 3.0
    for wrapped in (3.1, -3.1, -3.0):
        u = cm.unwrap_step(u, wrapped)
    assert u == pytest.approx(2 * math.pi - 3.0)


def test_unwrap_two_full_turns() -> None:
    """Iki tam tur boyunca acilmis aci kesintisiz artar."""
    u, yaw = 0.0, 0.0
    for _ in range(1000):
        yaw += 2 * 2 * math.pi / 1000
        u = cm.unwrap_step(u, cm.wrap_angle(yaw))
    assert u == pytest.approx(4 * math.pi, abs=1e-6)


def test_quaternion_yaw() -> None:
    """Duzlemsel quaternion dogru yaw acisina cevrilir."""
    for yaw in (-3.0, -0.5, 0.0, 1.0, 3.0):
        assert cm.quaternion_to_yaw(math.sin(yaw / 2), math.cos(yaw / 2)) == pytest.approx(yaw)


def test_rotation_from_turns() -> None:
    """Tam tur ve kalan aciyla donus buyuklugu dogru hesaplanir."""
    assert cm.rotation_from_turns(2, 30.0) == pytest.approx(math.radians(750.0))


def test_wheel_radius() -> None:
    """Tekerlek yaricapi mesafe / aci olarak hesaplanir; donmeyen tekerlekte None."""
    assert cm.wheel_radius_from_run(4.0, 40.0) == pytest.approx(0.10)
    assert cm.wheel_radius_from_run(-4.0, -40.0) == pytest.approx(0.10)
    assert cm.wheel_radius_from_run(1.0, 0.0) is None


def test_radius_scale() -> None:
    # odometry says 4.0 m, tape says 3.9 m -> radius shrinks by 2.5 %
    """Olcek kurali yaricapi olculen / odom oraniyla degistirir."""
    assert cm.radius_after_scale(0.10, 3.9, 4.0) == pytest.approx(0.0975)
    assert cm.radius_after_scale(0.10, 3.9, 0.0) is None


def test_heading_from_distances_sign() -> None:
    # Right wheel rolls further -> the vehicle turns left (CCW, positive).
    """Sag tekerlek fazla giderse yon saat yonunun tersi pozitiftir."""
    assert cm.heading_from_wheel_distances(1.00, 1.01, 0.5) == pytest.approx(0.02)
    assert cm.heading_from_wheel_distances(1.01, 1.00, 0.5) < 0


def test_wheel_distances_roundtrip() -> None:
    """Mesafeden yone ve yondan mesafeye donusum birbirinin tersidir."""
    dl, dr = cm.wheel_distances_from_heading(2.0, 0.04, 0.5)
    assert cm.heading_from_wheel_distances(dl, dr, 0.5) == pytest.approx(0.04)
    assert (dl + dr) / 2 == pytest.approx(2.0)


def test_radii_from_heading_recovers_true_radii() -> None:
    """Bitis yonundan gercek tekerlek yaricaplari geri bulunur."""
    r_l, r_r, b, theta = 0.098, 0.101, 0.535, 40.0
    d_l, d_r = r_l * theta, r_r * theta
    heading = (d_r - d_l) / b
    got_l, got_r = cm.radii_from_heading((d_l + d_r) / 2, heading, b, theta, theta)
    assert got_l == pytest.approx(r_l) and got_r == pytest.approx(r_r)
    assert cm.radius_ratio(got_l, got_r) == pytest.approx(r_r / r_l)


def test_track_width_from_spin() -> None:
    # odometry reports 4% more rotation than real -> real track is 4% wider
    """Iz genisligi odom ve gercek donus oranindan hesaplanir."""
    track = cm.track_width_from_spin(0.535, 4 * math.pi * 1.04, 4 * math.pi)
    assert track == pytest.approx(0.535 * 1.04)
    assert cm.track_width_from_spin(0.535, 1.0, 0.0) is None


def test_odom_rotation_from_wheels() -> None:
    # wheels turning opposite ways by the same angle: rotation = 2 r theta / b
    """Odometri donusu tekerlek aci farkindan hesaplanir."""
    assert cm.odom_rotation_from_wheels(-10.0, 10.0, 0.1, 0.5) == pytest.approx(4.0)


def test_pose_error() -> None:
    """Poz hatasi baslangic cercevesinde, eksik olcumler None kalarak hesaplanir."""
    e = cm.pose_error_in_start_frame((0.05, -0.02, 0.0), (0.0, 0.0, math.radians(3.0)))
    assert e['dx_m'] == pytest.approx(0.05) and e['dy_m'] == pytest.approx(-0.02)
    assert e['dist_m'] == pytest.approx(math.hypot(0.05, 0.02))
    assert e['dyaw_rad'] == pytest.approx(-math.radians(3.0))
    e = cm.pose_error_in_start_frame((0.05, 0.0, 0.0), (None, 0.0, None))
    assert e['dx_m'] is None and e['dist_m'] is None and e['dy_m'] == 0.0


def test_mean_std() -> None:
    """Ortalama ve sapma None degerleri atlar; bos girdide (None, None, 0) verir."""
    assert cm.mean_std([1.0, 3.0, None]) == (2.0, pytest.approx(math.sqrt(2.0)), 2)
    assert cm.mean_std([]) == (None, None, 0)
