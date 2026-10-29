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

"""build_covariance birim testleri (ROS gerekmez)."""

from odom_covariance_relay.covariance import build_covariance
import pytest


def test_diagonal_is_placed_on_matrix_diagonal() -> None:
    """Varyanslar 6x6 matrisin kosegenine, satir sirali yerlesir."""
    matrix = build_covariance([1.0, 2.0, 3.0, 4.0, 5.0, 6.0])
    assert len(matrix) == 36
    assert [matrix[i * 6 + i] for i in range(6)] == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]


def test_off_diagonal_is_zero() -> None:
    """Kose disi elemanlar sifirdir."""
    matrix = build_covariance([1.0] * 6)
    assert sum(matrix) == 6.0


def test_wrong_length_is_rejected() -> None:
    """Alti elemanli olmayan liste ValueError verir."""
    with pytest.raises(ValueError):
        build_covariance([1.0, 2.0])


def test_negative_variance_is_rejected() -> None:
    """Negatif varyans ValueError verir."""
    with pytest.raises(ValueError):
        build_covariance([1.0, 1.0, 1.0, 1.0, 1.0, -0.1])
