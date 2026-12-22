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

"""Ters monte lidar taramasinin duzeltilmesi."""

import math

from agv_manager.core.scan_match import LidarMount, scan_points_in_base, upright_scan
import numpy as np


def test_upright_scan_matches_mounted_points() -> None:
    """Duzeltilen tarama, ters montaji bilen nokta donusumu ile ayni noktalari verir."""
    ranges = [1.0, 2.0, 3.0, 4.0]
    angle_min, increment = math.radians(-30.0), math.radians(20.0)
    mount = LidarMount(0.0, 0.0, 0.0, True)
    expected = scan_points_in_base(ranges, angle_min, increment, 0.1, 10.0, mount)
    flipped, first_rad = upright_scan(ranges, angle_min, increment)
    result = scan_points_in_base(flipped, first_rad, increment, 0.1, 10.0,
                                 LidarMount(0.0, 0.0, 0.0, False))
    assert np.allclose(result[::-1], expected)
