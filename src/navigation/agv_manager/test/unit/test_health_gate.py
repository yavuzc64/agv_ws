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

"""motion_health karar kurallarinin birim testleri."""

from agv_manager.core.health_gate import HealthSample, is_wheel_untrusted, StuckConfirmer


def test_wheel_untrusted_needs_class_and_current_residual() -> None:
    """Sinif biti ve anlik artik birlikte gerekir."""
    assert is_wheel_untrusted(HealthSample(4, r_slip=0.2), 0.08, 0.08)
    assert is_wheel_untrusted(HealthSample(2, r_yaw=-0.2), 0.08, 0.08)
    assert is_wheel_untrusted(HealthSample(1, r_stall=0.2), 0.08, 0.08)
    # Alarm surup artik bittiyse ya da yaklasan cisim (negatif slip) ise tutulmaz.
    assert not is_wheel_untrusted(HealthSample(4, r_slip=0.01), 0.08, 0.08)
    assert not is_wheel_untrusted(HealthSample(4, r_slip=-0.5), 0.08, 0.08)
    assert not is_wheel_untrusted(HealthSample(0, r_slip=0.5), 0.08, 0.08)


def test_confirmer_requires_continuous_alarm_of_selected_class() -> None:
    """Alarm kesintisiz surmeli; onaydan sonra sayac sifirlanir."""
    confirmer = StuckConfirmer(5, 1.0, 0.08, 0.08)
    slipping = HealthSample(4, r_slip=0.2)
    assert not confirmer.step(0.0, slipping)
    assert not confirmer.step(0.5, HealthSample())
    assert not confirmer.step(0.6, slipping)
    assert not confirmer.step(1.5, slipping)
    assert confirmer.step(1.7, slipping)
    assert not confirmer.step(1.8, slipping)


def test_confirmer_ignores_single_wheel_class_by_default() -> None:
    """Tek teker sinifi varsayilan maskede gorevi kesmez."""
    confirmer = StuckConfirmer(5, 1.0, 0.08, 0.08)
    one_wheel = HealthSample(2, r_yaw=0.5)
    assert not confirmer.step(0.0, one_wheel)
    assert not confirmer.step(5.0, one_wheel)
