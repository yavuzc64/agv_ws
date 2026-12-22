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

"""cabin_exit testleri: kapi acikligi, yan duvar mesafesi ve direksiyon."""

import math

from agv_manager.core import cabin_exit

INC = math.radians(1.0)
MIN = math.radians(-120.0)


def _scan(fill: float, patches=()):
    """Sentetik tarama: fill ile dolu, patches (ilk, son derece, deger) uzerine yazilir."""
    count = int(round(240.0 / 1.0)) + 1
    ranges = [fill] * count
    for first_deg, last_deg, value in patches:
        for deg in range(first_deg, last_deg + 1):
            ranges[deg + 120] = value
    return ranges


def test_open_sector_found_in_front():
    """Onde acik sektor bulunur."""
    ranges = _scan(0.5, [(-20, 20, 3.0)])
    sectors = cabin_exit.open_sectors(ranges, MIN, INC, 1.5, math.radians(100), math.radians(15))
    assert len(sectors) == 1
    assert abs(sectors[0][0]) < math.radians(1.0)
    assert abs(sectors[0][1] - math.radians(41.0)) < math.radians(1.0)


def test_open_sector_offset_and_narrow_ignored():
    """Yandaki sektor bulunur, dar olan atlanir."""
    ranges = _scan(0.5, [(30, 50, 3.0), (-60, -55, 3.0)])
    sectors = cabin_exit.open_sectors(ranges, MIN, INC, 1.5, math.radians(100), math.radians(15))
    assert len(sectors) == 1
    assert abs(sectors[0][0] - math.radians(40.0)) < math.radians(1.0)


def test_nan_is_not_open_inf_is_open():
    """Donussuz isin acik, gecersiz isin acik degil."""
    ranges = _scan(0.5, [(-10, 10, float('inf'))])
    assert cabin_exit.open_sectors(ranges, MIN, INC, 1.5, math.radians(100),
                                   math.radians(15))
    ranges = _scan(0.5, [(-10, 10, float('nan'))])
    assert not cabin_exit.open_sectors(ranges, MIN, INC, 1.5, math.radians(100),
                                       math.radians(15))


def test_pick_sector_uses_hint():
    """Ipucuna yakin sektor secilir."""
    sectors = [(math.radians(-90), 0.5), (math.radians(80), 0.5)]
    assert cabin_exit.pick_sector(sectors, math.radians(70)) == sectors[1]
    assert cabin_exit.pick_sector([], 0.0) is None


def test_side_distances_and_steer():
    """Yan mesafeler olculur, yakin duvardan uzaga donulur."""
    # Sol duvar 0.4 m, sag duvar 0.6 m: robot sola yakin, saga donmeli.
    ranges = _scan(float('inf'), [(88, 90, 0.4 / math.sin(math.radians(89))),
                                  (-92, -90, 0.6 / math.sin(math.radians(89)))])
    left, right = cabin_exit.side_distances(ranges, MIN, INC, 0.05, 10.0, 0.0, 0.3, 0.8, 1.0, 2)
    assert abs(left - 0.4) < 0.02 and abs(right - 0.6) < 0.02
    omega = cabin_exit.steer_rad_s(left, right, 0.0, 1.0, 1.0, 0.3)
    assert omega < 0.0
    assert abs(cabin_exit.steer_rad_s(None, 0.5, 0.0, 1.0, 1.0, 0.3)) == 0.0
    assert cabin_exit.steer_rad_s(0.5, 0.5, 5.0, 1.0, 1.0, 0.3) == 0.3


def test_lateral_pd_damps_drift() -> None:
    """Merkeze hizla yaklasirken (yanal hata sifira gidiyor) turev donusu azaltir."""
    p_only = cabin_exit.steer_rad_s(0.30, 0.50, 0.0, 1.0, 2.0, 0.3)
    damped = cabin_exit.steer_rad_s(0.30, 0.50, 0.0, 1.0, 2.0, 0.3, 0.05, 4.0)
    assert p_only < 0.0 and p_only < damped


def test_guard_speed_slows_and_stops_before_contact() -> None:
    """Hiz bosluga orantili azalir, en az hizla yanasir, durma mesafesinde sifirdir."""
    assert cabin_exit.guard_speed_mps(None, 0.10, 1.0, 0.05, 0.45) == 0.45
    assert cabin_exit.guard_speed_mps(1.00, 0.10, 1.0, 0.05, 0.45) == 0.45
    assert abs(cabin_exit.guard_speed_mps(0.30, 0.10, 1.0, 0.05, 0.45) - 0.20) < 1e-9
    assert cabin_exit.guard_speed_mps(0.11, 0.10, 1.0, 0.05, 0.45) == 0.05
    assert cabin_exit.guard_speed_mps(0.10, 0.10, 1.0, 0.05, 0.45) == 0.0


def test_narrow_passage_needs_points_close_to_the_side():
    """Kenara yakin yuzey dar sayilir; uzak yan ve tam onundeki engel sayilmaz."""
    jamb = [(0.4, 0.34), (0.41, 0.34), (0.42, 0.34)]
    wide = [(x_m, 0.60) for x_m, _ in jamb]
    ahead = [(x_m, 0.05) for x_m, _ in jamb]
    assert cabin_exit.is_narrow(jamb, 0.3, 0.8, 0.20, 0.42, 3)
    assert not cabin_exit.is_narrow(jamb[:2], 0.3, 0.8, 0.20, 0.42, 3)
    assert not cabin_exit.is_narrow(wide + ahead, 0.3, 0.8, 0.20, 0.42, 3)
