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

"""Dolasma yolu kabul kararini denetler (ROS gerekmez)."""

from agv_manager.core.detour import is_detour_acceptable, path_length_m, remaining_length_m


def test_lengths() -> None:
    """Kirik cizgi uzunlugu ve robottan kalan uzunluk dogru hesaplanir."""
    path = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]
    assert path_length_m(path) == 7.0
    assert remaining_length_m(path, 3.0, 0.5) == 0.5 + 4.0
    assert remaining_length_m([], 1.0, 1.0) == 0.0


def test_short_detour_accepted_long_one_waits() -> None:
    """Kisa dolasma kabul; kalan yolun 3 katini ya da +15 m'yi asan dolasma reddedilir."""
    assert is_detour_acceptable(12.0, 10.0, 3.0, 15.0)
    assert not is_detour_acceptable(26.0, 10.0, 3.0, 15.0)
    assert not is_detour_acceptable(7.0, 2.0, 3.0, 15.0)
