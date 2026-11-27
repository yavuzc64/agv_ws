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

"""Yasak bolgeden duz cikis aramasinin testleri."""

import math

from agv_manager.core.keepout_exit import ExitRules, find_exit, is_near_keepout, straight_points
from agv_manager.core.scan_match import OccupancyMatcher
import numpy as np

RESOLUTION_M = 0.05
RULES = ExitRules()


def make_grid(filled):
    """6 m x 6 m izgara; filled (x0, x1, y0, y1) [m] dikdortgenleri dolu."""
    grid = np.zeros((120, 120), dtype=np.int16)
    for x0, x1, y0, y1 in filled:
        grid[int(y0 / RESOLUTION_M):int(y1 / RESOLUTION_M),
             int(x0 / RESOLUTION_M):int(x1 / RESOLUTION_M)] = 100
    return OccupancyMatcher(grid.ravel(), 120, 120, RESOLUTION_M, 0.0, 0.0, 0.0)


def test_exit_leaves_keepout_by_the_shortest_way():
    """Bolge icinden en yakin kenara, paya uyan noktaya cikilir."""
    keepout = make_grid([(0.0, 6.0, 0.0, 3.0)])
    start = (3.0, 2.8)
    exit_point = find_exit(keepout, make_grid([]), start, (3.0, 5.0), RULES)
    assert exit_point is not None
    assert exit_point[1] >= 3.0 + RULES.clearance_m - RESOLUTION_M
    assert math.dist(start, exit_point) < 0.75
    assert not is_near_keepout(keepout, exit_point, RULES.clearance_m)


def test_wall_redirects_the_exit():
    """En kisa yonde duvar varsa baska yonden cikilir."""
    keepout = make_grid([(2.0, 4.0, 2.0, 4.0)])
    walls = make_grid([(1.5, 4.5, 4.2, 4.4)])
    exit_point = find_exit(keepout, walls, (3.0, 3.8), (3.0, 5.5), RULES)
    assert exit_point is not None
    assert exit_point[1] < 4.0


def test_no_exit_when_walls_surround():
    """Her yon duvarsa cikis yoktur."""
    keepout = make_grid([(2.5, 3.5, 2.5, 3.5)])
    walls = make_grid([(0.0, 6.0, 0.0, 2.4), (0.0, 6.0, 3.6, 6.0),
                       (0.0, 2.4, 0.0, 6.0), (3.6, 6.0, 0.0, 6.0)])
    assert find_exit(keepout, walls, (3.0, 3.0), (5.0, 5.0), RULES) is None


def test_straight_points_include_both_ends():
    """Parca uclari icerir ve aralik siniri asmaz."""
    points = straight_points((0.0, 0.0), (0.23, 0.0), 0.05)
    assert points[0] == (0.0, 0.0)
    assert math.dist(points[-1], (0.23, 0.0)) < 1e-9
    assert max(math.dist(a, b) for a, b in zip(points, points[1:])) <= 0.05 + 1e-9
