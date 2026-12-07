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

"""Takilma noktasi, kurtulma dogrulamasi, arka bosluk ve yol yonu testleri."""

import math

from agv_manager.core.recovery_check import (
    find_anchor, freer_side, heading_to_path, is_rear_clear, PoseBuffer, verify_escape)
from agv_manager.core.scan_match import OccupancyMatcher, SearchWindow
import numpy as np

RESOLUTION_M = 0.05
SIZE = 160                     # 8 m x 8 m


def make_matcher() -> OccupancyMatcher:
    """Dort duvari ve asimetrik bir cikintisi olan oda haritasi."""
    grid = np.zeros((SIZE, SIZE), dtype=np.int16)
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
    grid[100:104, 100:130] = 100
    return OccupancyMatcher(grid.ravel(), SIZE, SIZE, RESOLUTION_M, 0.0, 0.0, 0.05)


def scan_from(x_m: float, y_m: float, yaw_rad: float) -> np.ndarray:
    """Verilen pozdan gorulen duvar ve cikinti noktalari (base_link)."""
    along = np.arange(0.025, 8.0, 0.05)
    edge = np.full_like(along, 0.025)
    block_x = np.arange(5.025, 6.5, 0.05)
    world = np.vstack((
        np.column_stack((along, edge)), np.column_stack((along, 8.0 - edge)),
        np.column_stack((edge, along)), np.column_stack((8.0 - edge, along)),
        np.column_stack((block_x, np.full_like(block_x, 5.025)))))
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    dx, dy = world[:, 0] - x_m, world[:, 1] - y_m
    return np.column_stack((c * dx + s * dy, -s * dx + c * dy))


def test_pose_buffer_keeps_the_latest_samples_at_fixed_period() -> None:
    """Tampon araliktan sik ornegi atar ve yalniz son pozlari tutar."""
    buffer = PoseBuffer(0.5, 3)
    for step in range(20):
        buffer.add(step * 0.1, (step * 1.0, 0.0, 0.0))
    assert [pose[0] for pose in buffer.newest_first()] == [15.0, 10.0, 5.0]
    buffer.clear()
    assert buffer.newest_first() == []


def test_anchor_is_the_recorded_pose_that_fits_the_scan() -> None:
    """Pozlar ileri kaysa da tarama, robotun gercekte kaldigi eski pozu secer."""
    poses = [(4.8, 3.0, 0.0), (4.0, 3.0, 0.0), (3.0, 3.0, 0.0)]
    anchor = find_anchor(make_matcher(), scan_from(3.0, 3.0, 0.0), poses,
                         SearchWindow(xy_range_m=0.2, yaw_range_rad=math.radians(6.0)))
    assert math.hypot(anchor.x_m - 3.0, anchor.y_m - 3.0) < 0.1
    assert anchor.ratio > 0.9


def _verify(actual_x_m: float, believed_x_m: float):
    """Robot actual'da, AMCL believed'da, takilma noktasi x = 3 iken dogrulama."""
    window = SearchWindow(xy_range_m=1.0, xy_step_m=0.1, yaw_range_rad=math.radians(4.0))
    fine = SearchWindow(xy_range_m=0.1, xy_step_m=0.025, yaw_range_rad=math.radians(2.0),
                        yaw_step_rad=math.radians(1.0))
    return verify_escape(
        make_matcher(), scan_from(actual_x_m, 3.0, 0.0),
        [(believed_x_m, 3.0, 0.0), (3.0, 3.0, 0.0)], (3.0, 3.0, 0.0), window, fine, 0.5, 0.25)


def test_phantom_progress_is_rejected() -> None:
    """Odometri 0.8 m ilerlemis gorunse de tarama yerinde kaldigini gosterir."""
    check = _verify(actual_x_m=3.0, believed_x_m=3.8)
    assert check.is_localized and not check.is_escaped
    assert check.distance_m < 0.1


def test_real_progress_is_confirmed() -> None:
    """Gercekten uzaklasan robot kurtulmus sayilir."""
    check = _verify(actual_x_m=3.6, believed_x_m=3.4)
    assert check.is_escaped
    assert abs(check.distance_m - 0.6) < 0.1


def test_rear_clearance_uses_map_and_keepout() -> None:
    """Arkada duvar, harita disi ya da yasak bolge varsa geri gidilmez."""
    matcher = make_matcher()
    assert is_rear_clear(matcher, (3.0, 3.0, 0.0), 0.6, 0.65, 0.6)
    assert not is_rear_clear(matcher, (0.8, 3.0, 0.0), 0.6, 0.65, 0.6)
    assert is_rear_clear(matcher, (1.1, 3.0, 0.0), 0.6, 0.65, 0.6)
    mask = np.zeros((SIZE, SIZE), dtype=np.int16)
    mask[:, 40:44] = 100          # x = 2.0 .. 2.2 m yasak serit
    keepout = OccupancyMatcher(mask.ravel(), SIZE, SIZE, RESOLUTION_M, 0.0, 0.0, 0.0, 0.0)
    assert not is_rear_clear(matcher, (3.0, 3.0, 0.0), 0.6, 0.65, 0.6, keepout)
    assert is_rear_clear(matcher, (3.0, 3.0, math.pi), 0.6, 0.65, 0.6, keepout)


def test_heading_points_along_path_and_is_limited() -> None:
    """Yon, yolun ilerisine bakar; sinirlanir; yol arkadaysa ya da yoksa sifirdir."""
    path = [(i * 0.1, i * 0.05) for i in range(40)]
    assert abs(heading_to_path(path, (0.0, 0.0, 0.0), 1.0, 1.0) - math.atan2(0.5, 1.0)) < 0.05
    assert heading_to_path(path, (0.0, 0.0, 0.0), 1.0, 0.2) == 0.2
    assert heading_to_path(path, (0.0, 0.0, math.pi), 1.0, 0.6) == 0.0
    assert heading_to_path([], (0.0, 0.0, 0.0), 1.0, 0.6) == 0.0


def test_freer_side_prefers_the_open_side() -> None:
    """Solu duvar olan robot icin sag taraf secilir; keepout da engel sayilir."""
    grid = np.zeros((100, 100), dtype=np.int8)
    grid[60:, :] = 100
    wall = OccupancyMatcher(grid.ravel(), 100, 100, 0.1, 0.0, 0.0, 0.0, 0.0)
    assert freer_side(wall, (5.0, 5.0, 0.0)) == -1
    assert freer_side(wall, (5.0, 5.0, math.pi)) == 1
    open_map = OccupancyMatcher(
        np.zeros(10000, dtype=np.int8), 100, 100, 0.1, 0.0, 0.0, 0.0, 0.0)
    assert freer_side(open_map, (5.0, 5.0, 0.0)) == 0
    assert freer_side(open_map, (5.0, 5.0, 0.0), wall) == -1
