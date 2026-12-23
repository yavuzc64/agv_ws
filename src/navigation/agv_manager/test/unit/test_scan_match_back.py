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

"""Yon boyunca geri poz aramasinin birim testi."""

import math

from agv_manager.core.scan_match import (
    find_better_pose, OccupancyMatcher, search_around_centers, search_best_pose, SearchRules,
    SearchWindow)
import numpy as np


def test_back_search_finds_pose_lost_behind_the_estimate() -> None:
    """Tahmin 4 m ileri kacmissa yakin arama bulamaz, geri arama bulur."""
    resolution = 0.05
    grid = np.zeros((80, 300), dtype=np.int16)
    grid[10, :] = grid[70, :] = 100
    grid[10:70, 200] = 100          # koridorda tek ozellik: x = 10 m'de duvar parcasi
    matcher = OccupancyMatcher(grid.ravel(), 300, 80, resolution, 0.0, 0.0, 0.05)
    side = np.linspace(-1.0, 1.0, 40)
    points = np.concatenate((
        np.column_stack((np.full(60, 3.0), np.linspace(-1.4, 1.4, 60))),
        np.column_stack((side, np.full(40, 1.5))), np.column_stack((side, np.full(40, -1.5)))))
    true_x, y = 7.0, 2.0
    near = search_best_pose(matcher, points, true_x + 4.0, y, 0.0, SearchWindow())
    back = search_best_pose(matcher, points, true_x + 4.0, y, 0.0,
                            SearchWindow(back_range_m=6.0, xy_step_m=0.1))
    assert near.ratio < back.ratio
    assert abs(back.x_m - true_x) < 0.15
    assert back.ratio > 0.9


def test_search_never_places_robot_in_wall_or_unknown() -> None:
    """En iyi uyum duvar dibinde ya da bilinmeyen alandaysa o poz secilmez."""
    grid = np.zeros((80, 120), dtype=np.int16)
    grid[:, 60] = 100
    grid[:, 61:] = -1
    matcher = OccupancyMatcher(grid.ravel(), 120, 80, 0.05, 0.0, 0.0, 0.05)
    points = np.column_stack((np.full(40, 1.0), np.linspace(-1.0, 1.0, 40)))
    # Taramayi duvara tam oturtan merkez x = 2.0 m; x = 4.0 m (bilinmeyen alan) aday olamaz.
    inside = search_best_pose(matcher, points, 2.3, 2.0, 0.0, SearchWindow())
    assert abs(inside.x_m - 2.0) < 0.1 and matcher.can_stand(inside.x_m, inside.y_m)
    outside = search_best_pose(matcher, points, 4.5, 2.0, 0.0, SearchWindow())
    assert outside.ratio == 0.0 and outside.x_m == 4.5


def test_better_pose_needs_gain_and_stronger_match_for_jumps() -> None:
    """Yakin duzeltme kazanc ister; sicrama icin ayrica yuksek uyum gerekir."""
    grid = np.zeros((80, 120), dtype=np.int16)
    grid[:, 60] = 100
    matcher = OccupancyMatcher(grid.ravel(), 120, 80, 0.05, 0.0, 0.0, 0.05)
    wall = np.column_stack((np.full(20, 1.0), np.linspace(-1.0, 1.0, 20)))
    unknown = np.column_stack((np.full(20, -1.5), np.linspace(-1.0, 1.0, 20)))
    points = np.concatenate((wall, unknown))      # dogru pozda uyum %50
    rules = SearchRules(min_match=0.25, jump_m=0.3, jump_min_match=0.55, min_gain=0.1)
    near, is_near = find_better_pose(
        matcher, points, (2.2, 2.0, 0.0), 0.0, [SearchWindow()], rules)
    assert is_near and abs(near.x_m - 2.0) < 0.1
    far, is_far = find_better_pose(
        matcher, points, (2.45, 2.0, 0.0), 0.0, [SearchWindow()], rules)
    assert not is_far and abs(far.x_m - 2.0) < 0.1
    _, is_gain = find_better_pose(
        matcher, points, (2.0, 2.0, 0.0), 0.5, [SearchWindow()], rules)
    assert not is_gain


def test_pose_inside_wall_is_replaced_without_gain():
    """Duvardaki tahmin icin uyum artmasa da durulabilen yakin poz kabul edilir."""
    grid = np.zeros((100, 100), dtype=np.int16)
    grid[60, :] = 100
    matcher = OccupancyMatcher(grid.ravel(), 100, 100, 0.05, 0.0, 0.0, 0.1)
    # Duvar, yarim metre yanindan bakan pozda taramaya oturur.
    points = np.array([[0.1 * i, -0.5] for i in range(-10, 11)])
    rules = SearchRules(min_match=0.25, jump_m=0.6, jump_min_match=0.55, min_gain=0.1)
    window = SearchWindow(xy_range_m=0.5)
    assert not matcher.can_stand_at(2.5, 3.0)
    best, is_better = find_better_pose(matcher, points, (2.5, 3.0, 0.0), 1.0, [window], rules)
    assert is_better
    assert matcher.can_stand_at(best.x_m, best.y_m)


def test_full_turn_search_finds_pose_far_from_expected_heading() -> None:
    """Beklenen yonden 65 derece ve yarim metre uzaktaki poz bulunur (saha 2026-12-22)."""
    grid = np.zeros((80, 100), dtype=np.int16)
    grid[10, 10:90] = grid[70, 10:60] = 100
    grid[10:70, 10] = grid[10:50, 90] = 100
    matcher = OccupancyMatcher(grid.ravel(), 100, 80, 0.05, 0.0, 0.0, 0.05)
    rows, cols = np.nonzero(grid)
    world = np.column_stack(((cols + 0.5) * 0.05, (rows + 0.5) * 0.05))
    x_m, y_m, yaw_rad = 2.6, 1.7, math.radians(-40.0)
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    points = (world - (x_m, y_m)) @ np.array([[c, -s], [s, c]])
    best = search_around_centers(
        matcher, points, [(2.2, 2.0, math.radians(25.0))], 0.8)
    assert best.ratio > 0.9
    assert math.hypot(best.x_m - x_m, best.y_m - y_m) < 0.1
    assert abs(math.remainder(best.yaw_rad - yaw_rad, 2.0 * math.pi)) < math.radians(4.0)


def test_symmetric_room_keeps_the_expected_heading() -> None:
    """Oda ters yonden ayni gorunuyorsa beklenen yone yakin olan poz secilir."""
    grid = np.zeros((60, 80), dtype=np.int16)
    grid[10, 10:71] = grid[50, 10:71] = 100
    grid[10:51, 10] = grid[10:51, 70] = 100
    matcher = OccupancyMatcher(grid.ravel(), 80, 60, 0.05, 0.0, 0.0, 0.05)
    rows, cols = np.nonzero(grid)
    points = np.column_stack(((cols + 0.5) * 0.05, (rows + 0.5) * 0.05)) - (2.025, 1.525)
    for expected in (0.2, math.pi - 0.2):
        best = search_around_centers(matcher, points, [(2.1, 1.5, expected)], 0.8)
        assert best.ratio > 0.9
        assert abs(math.remainder(best.yaw_rad - expected, 2.0 * math.pi)) < 0.4
