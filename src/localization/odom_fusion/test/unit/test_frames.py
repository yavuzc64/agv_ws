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

"""frames.rotate_by_quaternion birim testleri (ROS gerekmez)."""

import math

from odom_fusion.frames import rotate_by_quaternion
import pytest

HALF = math.sqrt(0.5)


def test_identity_leaves_vector_unchanged() -> None:
    """Birim kuaterniyon vektoru degistirmez."""
    assert rotate_by_quaternion((0.0, 0.0, 0.0, 1.0), (1.0, 2.0, 3.0)) == pytest.approx(
        (1.0, 2.0, 3.0))


def test_quarter_turn_about_z_maps_x_to_y() -> None:
    """Z etrafinda 90 derece x eksenini y eksenine tasir."""
    out = rotate_by_quaternion((0.0, 0.0, HALF, HALF), (1.0, 0.0, 0.0))
    assert out == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)


def test_non_unit_quaternion_is_normalized() -> None:
    """Normlanmamis kuaterniyon ayni donusu verir."""
    out = rotate_by_quaternion((0.0, 0.0, 2.0 * HALF, 2.0 * HALF), (1.0, 0.0, 0.0))
    assert out == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)


def test_zero_quaternion_raises() -> None:
    """Sifir uzunluklu kuaterniyon ValueError verir."""
    with pytest.raises(ValueError):
        rotate_by_quaternion((0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0))


def test_optical_frame_up_rotation_becomes_positive_yaw() -> None:
    """Optik cercevede -y (yukari) etrafinda donus base_link'te +z (sola yaw) olur."""
    # base_link <- camera_imu_optical_frame, kamera pitch 0: tf2_echo RPY (-90, 0, -90) derece.
    optical_to_base = (-0.5, 0.5, -0.5, 0.5)
    out = rotate_by_quaternion(optical_to_base, (0.0, -1.0, 0.0))
    assert out == pytest.approx((0.0, 0.0, 1.0), abs=1e-12)
