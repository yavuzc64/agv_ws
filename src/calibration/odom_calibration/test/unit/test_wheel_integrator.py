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

"""WheelIntegrator birim testleri; altin degerler roboteq_driver test_diff_drive.cpp'dendir."""

import math

from odom_calibration.wheel_integrator import WheelIntegrator
import pytest

TAU = 2.0 * math.pi


def make(radius_left: float = 0.10, radius_right: float = 0.10, track: float = 0.50,
         window: float = 0.0) -> WheelIntegrator:
    """Surucu testlerindeki geometriyle (r=0.10, iz=0.50) bir entegrator kurar."""
    return WheelIntegrator(radius_left, radius_right, track, window)


def drive(it: WheelIntegrator, left_total: float, right_total: float, steps: int,
          dt: float = 0.01, start: float = 0.0) -> None:
    """Toplam tekerlek acilarini `steps` esit adimda, `dt` aralikla besler."""
    it.update(start, 0.0, 0.0)
    for i in range(1, steps + 1):
        it.update(start + i * dt, left_total * i / steps, right_total * i / steps)


def test_straight_line_one_wheel_revolution() -> None:
    """Iki tekerlek bir tur donerse 2*pi*r ilerlenir, yon ve y degismez."""
    it = make()
    drive(it, TAU, TAU, 100)
    assert it.x == pytest.approx(TAU * 0.10, abs=1e-9)
    assert it.y == pytest.approx(0.0, abs=1e-12)
    assert it.yaw == pytest.approx(0.0, abs=1e-12)
    assert it.v == pytest.approx(TAU * 0.10, rel=1e-6)
    assert it.w == pytest.approx(0.0, abs=1e-9)


def test_rotate_in_place_quarter_turn() -> None:
    """Zit yonlu esit acilar yerinde ceyrek tur verir; konum sabit kalir."""
    it = make()
    angle = (math.pi / 2.0) * 0.50 / 2.0 / 0.10       # her tekerlek pi/4 * iz kadar yol alir
    drive(it, -angle, angle, 100)
    assert it.yaw == pytest.approx(math.pi / 2.0, abs=1e-9)
    assert it.x == pytest.approx(0.0, abs=1e-9)
    assert it.y == pytest.approx(0.0, abs=1e-9)


def test_arc_matches_analytic_for_any_step_count() -> None:
    """Sol 1 tur, sag 2 tur: R = 0.75 m yay; tek adimda tam, cok adimda ~0.2 mm icinde."""
    dth = TAU * 0.10 * (2.0 - 1.0) / 0.50
    radius = 0.75
    for steps in (1, 7, 100):
        it = make()
        drive(it, TAU, 2.0 * TAU, steps)
        assert it.x == pytest.approx(radius * math.sin(dth), abs=1e-9)
        assert it.y == pytest.approx(radius * (1.0 - math.cos(dth)), abs=1e-9)
        assert it.yaw == pytest.approx(dth, abs=1e-9)


def test_unequal_radii_turn_a_straight_command() -> None:
    """Ayni aciya farkli sol/sag yaricap sistematik donus uretir: dth = (rR - rL) * aci / iz."""
    it = make(radius_left=0.098, radius_right=0.099)
    drive(it, TAU, TAU, 100)
    assert it.heading_unwrapped == pytest.approx((0.099 - 0.098) * TAU / 0.50, abs=1e-12)


def test_first_sample_is_only_a_baseline() -> None:
    """Ilk ornek tabandir: acilar buyuk olsa da poz hareket etmez ve False doner."""
    it = make()
    assert it.update(1.0, 123.0, -45.0) is False
    assert (it.x, it.y, it.yaw, it.updates) == (0.0, 0.0, 0.0, 0)
    assert it.update(1.01, 123.1, -44.9) is True


def test_non_advancing_stamps_are_ignored() -> None:
    """Esit ya da geriye giden zaman damgasi atilir ve tabani bozmaz."""
    it = make()
    it.update(1.0, 0.0, 0.0)
    assert it.update(1.0, 1.0, 1.0) is False
    assert it.update(0.5, 1.0, 1.0) is False
    assert it.update(1.01, 0.1, 0.1) is True
    assert it.x == pytest.approx(0.1 * 0.10, abs=1e-12)


def test_reset_zeroes_pose_and_rebaselines() -> None:
    """Sifirlama pozu siler; sonraki ornek yeni taban olur."""
    it = make()
    drive(it, TAU, TAU, 10)
    assert it.x > 0.5
    it.reset()
    assert (it.x, it.y, it.yaw) == (0.0, 0.0, 0.0)
    assert it.update(5.0, 99.0, 99.0) is False


def test_geometry_can_change_between_updates() -> None:
    """Yaricap degisince sonraki adimlar yeni degerle hesaplanir."""
    it = make()
    it.update(0.0, 0.0, 0.0)
    it.update(0.01, 1.0, 1.0)
    first = it.x
    it.radius_left = it.radius_right = 0.20
    it.update(0.02, 2.0, 2.0)
    assert it.x - first == pytest.approx(0.20, abs=1e-12)


def test_two_spins_accumulate_unwrapped_heading() -> None:
    """Iki tam tur sonunda sarilmamis yon 4*pi, sarili yaw ise (-pi, pi] icindedir."""
    it = make()
    angle = 2.0 * TAU * 0.50 / 2.0 / 0.10
    drive(it, -angle, angle, 400)
    assert it.heading_unwrapped == pytest.approx(2.0 * TAU, abs=1e-6)
    assert -math.pi < it.yaw <= math.pi


def test_twist_window_gives_the_mean_speed() -> None:
    """Sabit hizda pencereli hiz ortalamaya oturur; durunca sifira iner."""
    it = make(window=0.05)
    it.update(0.0, 0.0, 0.0)
    for i in range(1, 51):
        it.update(0.01 * i, 0.3 * i, 0.3 * i)
    assert it.v == pytest.approx(0.3 * 0.10 / 0.01, rel=1e-6)
    for i in range(51, 58):
        it.update(0.01 * i, 0.3 * 50, 0.3 * 50)
    assert it.v == pytest.approx(0.0, abs=1e-9)
