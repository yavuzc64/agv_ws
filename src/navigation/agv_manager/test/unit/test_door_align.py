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

"""door_align testleri: en dar gecit, kayma yonu ve gecis seridi."""

import math

from agv_manager.core import door_align


def _walls(left_m: float, right_m: float, first_m: float, last_m: float):
    """Iki yanda x boyunca 2 cm aralikli duvar noktalari."""
    xs = [first_m + 0.02 * i for i in range(int((last_m - first_m) / 0.02))]
    return [(x, left_m) for x in xs] + [(x, -right_m) for x in xs]


def test_gap_picks_door_frame_and_shifts_away_from_close_side():
    """Kasaya yakin taraftan uzaga kayma istenir."""
    points = _walls(0.29, 0.51, 0.8, 1.0) + _walls(0.41, 0.72, 1.4, 1.8)
    gap = door_align.narrowest_gap(points, 0.4, 1.8, 1.0)
    assert abs(gap.width_m - 0.80) < 1e-6
    assert abs(gap.shift_m + 0.11) < 1e-6
    assert abs(gap.ahead_m - 0.9) < 0.11


def test_gap_needs_both_sides():
    """Tek tarafli duvar gecit sayilmaz."""
    assert door_align.narrowest_gap([(0.9, 0.3)] * 10, 0.4, 1.8, 1.0) is None


def test_corridor_ignores_side_frames():
    """Seridin disindaki kasa engel sayilmaz, ortadaki sayilir."""
    frames = [(0.9, 0.35)] * 5 + [(3.0, 0.0)] * 5
    assert abs(door_align.corridor_clearance_m(frames, 0.30, 0.30) - 2.7) < 1e-6
    person = frames + [(1.2, 0.1)] * 5
    assert abs(door_align.corridor_clearance_m(person, 0.30, 0.30) - 0.9) < 1e-6


def test_back_wall_is_wall_but_legs_and_box_are_not() -> None:
    """Dip duvar duz ve dik; iki bacak ya da dar kutu duvar sayilmaz (saha 2026-12-21 olculeri)."""
    rad = math.radians(30.0)
    wall = [(0.70 + 0.002 * ((i % 3) - 1), -0.30 + 0.01 * i) for i in range(61)]
    fit = door_align.front_wall(wall, 0.30, 0.30, 0.40)
    assert abs(fit.ahead_m - 0.40) < 0.01 and fit.length_m > 0.55
    assert door_align.is_wall(fit, 0.45, 0.015, rad)
    # Kabinin ortasinda duran insan: bacaklar 0.7 m'de, dip duvar 1.3 m'de.
    back = [(1.30, -0.30 + 0.01 * i) for i in range(61)]
    legs = []
    for centre_y in (0.05, -0.20):
        legs += [(0.76 - 0.06 * math.cos(a), centre_y + 0.06 * math.sin(a))
                 for a in [-1.3 + 0.1 * i for i in range(27)]]
    assert not door_align.is_wall(door_align.front_wall(legs + back, 0.30, 0.30, 0.40),
                                  0.45, 0.015, rad)
    box = [(0.65, -0.12 + 0.01 * i) for i in range(25)]
    assert not door_align.is_wall(door_align.front_wall(box + back, 0.30, 0.30, 0.40),
                                  0.45, 0.015, rad)


def test_slanted_side_wall_is_not_back_wall() -> None:
    """Robot yan duvara egik bakiyorsa (45 derece) dip duvar sayilmaz."""
    side = [(0.50 + 0.01 * i, -0.30 + 0.01 * i) for i in range(61)]
    fit = door_align.front_wall(side, 0.30, 0.30, 0.80)
    assert abs(math.degrees(fit.angle_rad) - 45.0) < 1.0
    assert not door_align.is_wall(fit, 0.30, 0.015, math.radians(30.0))
    assert not door_align.is_wall(None, 0.45, 0.015, 1.0)


def test_contact_reports_side_of_points_at_the_front_corner():
    """Kose temasinda yan isaretiyle doner; yandan gecen kasa ve uzak engel sayilmaz."""
    corner = [(0.29, 0.27), (0.30, 0.27), (0.31, 0.27)]
    assert door_align.contact_y(corner, 0.29, 0.26, 0.34) > 0.0
    assert door_align.contact_y([(x, -y) for x, y in corner], 0.29, 0.26, 0.34) < 0.0
    assert door_align.contact_y([(x, 0.33) for x, _ in corner], 0.29, 0.26, 0.34) is None
    assert door_align.contact_y([(0.45, 0.27)] * 3, 0.29, 0.26, 0.34) is None
