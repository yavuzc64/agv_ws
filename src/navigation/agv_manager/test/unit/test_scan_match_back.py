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

from agv_manager.core.scan_match import OccupancyMatcher, search_best_pose, SearchWindow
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
