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

"""StandstillHold ve sifir hiz kovaryansi birim testleri (ROS gerekmez)."""

from odom_fusion.standstill import StandstillHold, zero_twist_covariance


def test_holds_only_after_stale_timeout_and_releases_on_data() -> None:
    """Veri sure boyunca gelmezse tutar, gelince birakir; acilista da sure sayilir."""
    hold = StandstillHold(0.3, 0.0)
    assert not hold.is_holding(0.2)
    assert hold.is_holding(0.4)
    hold.on_odom(1.0)
    assert not hold.is_holding(1.2)
    assert hold.is_holding(1.31)


def test_zero_covariance_is_tight_on_used_axes() -> None:
    """vx, vy ve wz dar; diger kosegenler genis; kosegen disi sifir."""
    covariance = zero_twist_covariance(1e-6, 2e-6, 1e-3)
    assert len(covariance) == 36
    assert covariance[0] == covariance[7] == 1e-6 and covariance[35] == 2e-6
    assert covariance[14] == covariance[21] == covariance[28] == 1e-3
    assert sum(1 for value in covariance if value != 0.0) == 6
