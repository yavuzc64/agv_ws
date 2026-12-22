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

"""Lidar patinaj duzeltmesinin birim testleri."""

from odom_fusion.lidar_correction import LidarSlipCorrection
import pytest


def make(slip: float, is_valid: bool = True) -> LidarSlipCorrection:
    """Olcumu t = 10 s aninda verilmis duzeltici."""
    correction = LidarSlipCorrection(0.08, 0.2, 0.02)
    correction.update(10.0, slip, is_valid)
    return correction


@pytest.mark.parametrize('wheel, slip, expected', [
    (0.2, 0.2, 0.0), (-0.2, 0.2, 0.0), (0.3, 0.1, 0.2), (0.2, -0.1, 0.3), (-0.2, -0.1, -0.3)])
def test_large_slip_is_removed_in_wheel_direction(wheel, slip, expected):
    """Esik ustu patinaj teker yonunde cikarilir."""
    assert make(slip).apply(10.05, wheel) == pytest.approx(expected)


@pytest.mark.parametrize('correction, stamp, wheel', [
    (make(0.05), 10.05, 0.2), (make(0.2, False), 10.05, 0.2), (make(0.2), 10.5, 0.2),
    (make(0.2), 10.05, 0.0), (LidarSlipCorrection(0.08, 0.2, 0.02), 10.0, 0.2)])
def test_wheel_speed_passes_through(correction, stamp, wheel):
    """Kucuk fark, gecersiz, eski ya da olmayan olcum ve duran teker aynen gecer."""
    assert correction.apply(stamp, wheel) == wheel
