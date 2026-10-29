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

"""Kovaryans matrisi kurma yardimcilari (saf mantik, ROS yok)."""

from typing import List, Sequence

MATRIX_SIDE = 6


def build_covariance(diagonal: Sequence[float]) -> List[float]:
    """Alti elemanli kose gen listesinden 6x6 kovaryans matrisini (36 eleman) kurar.

    Args:
        diagonal: x, y, z, roll, pitch, yaw sirasiyla varyanslar (birim karesi).

    Returns:
        Satir sirali 36 elemanli liste; kose disi elemanlar sifirdir.

    Raises:
        ValueError: Liste 6 elemanli degilse veya bir varyans negatifse.
    """
    if len(diagonal) != MATRIX_SIDE:
        raise ValueError(f'kovaryans kosegeni {MATRIX_SIDE} elemanli olmali: {len(diagonal)}')
    if any(value < 0.0 for value in diagonal):
        raise ValueError(f'varyans negatif olamaz: {list(diagonal)}')
    matrix = [0.0] * (MATRIX_SIDE * MATRIX_SIDE)
    for index, value in enumerate(diagonal):
        matrix[index * MATRIX_SIDE + index] = float(value)
    return matrix
