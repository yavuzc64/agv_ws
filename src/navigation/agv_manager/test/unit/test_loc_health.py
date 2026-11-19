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

"""Lokalizasyon sagligi histerezisini sahte saatle denetler (ROS gerekmez)."""

from agv_manager.core.loc_health import LocHealth, LocHealthConfig, LocState


def _health() -> LocHealth:
    """Varsayilan esiklerle (0.25 / 0.45, 3 s / 1 s) izleyici dondurur."""
    return LocHealth(LocHealthConfig())


def test_becomes_ok_after_high_ratio_holds() -> None:
    """Yuksek oran ok_after_s surunce OK olur."""
    health = _health()
    assert health.update(0.0, 0.8) is LocState.UNKNOWN
    assert health.update(1.0, 0.8) is LocState.OK


def test_short_drop_is_not_lost() -> None:
    """Gecen insan gibi kisa dusus kayip sayilmaz; arada DEGRADED gorunur."""
    health = _health()
    health.update(0.0, 0.8)
    health.update(1.0, 0.8)
    assert health.update(2.0, 0.1) is LocState.DEGRADED
    assert health.update(4.5, 0.1) is LocState.DEGRADED
    assert health.update(5.0, 0.3) is LocState.DEGRADED
    assert health.update(5.5, 0.1) is LocState.DEGRADED


def test_sustained_drop_is_lost_and_needs_high_ratio_to_recover() -> None:
    """Uzun dusus LOST; esikler arasi oran LOST'tan cikarmaz, yuksek oran surunce OK."""
    health = _health()
    health.update(0.0, 0.8)
    health.update(1.0, 0.8)
    health.update(2.0, 0.1)
    assert health.update(5.0, 0.1) is LocState.LOST
    assert health.update(6.0, 0.35) is LocState.LOST
    health.update(7.0, 0.6)
    assert health.update(7.5, 0.6) is LocState.LOST
    assert health.update(8.0, 0.6) is LocState.OK


def test_missing_measurements_become_unknown() -> None:
    """Olcum max_age_s gelmezse UNKNOWN; tek kacan olcum durumu bozmaz."""
    health = _health()
    health.update(0.0, 0.8)
    health.update(1.0, 0.8)
    assert health.update(2.0, None) is LocState.OK
    assert health.update(3.5, None) is LocState.UNKNOWN and health.ratio is None
