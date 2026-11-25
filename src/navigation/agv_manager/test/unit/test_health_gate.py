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


def _run(confirmer: StuckConfirmer, pattern: str) -> list:
    """Her karakter 0.1 s: x patinaj, . temiz; onay anlarinin sirasini dondurur."""
    slipping = HealthSample(4, r_slip=0.2)
    return [index for index, mark in enumerate(pattern)
            if confirmer.step(0.1 * index, slipping if mark == 'x' else HealthSample())]


def test_confirmer_adds_up_interrupted_alarm_inside_window() -> None:
    """Kesintili alarm pencere icinde toplanir; onaydan sonra sayac sifirlanir."""
    assert _run(StuckConfirmer(5, 0.6, 0.08, 0.08, 1.5), '.xxx..xxx.') == [8]
    assert _run(StuckConfirmer(5, 0.6, 0.08, 0.08, 1.5), '.xxxxxxxx') == [6]


def test_confirmer_forgets_alarm_older_than_window() -> None:
    """Seyrek kisa alarmlar birikmez."""
    pattern = ('.xx' + '.' * 15) * 4
    assert _run(StuckConfirmer(5, 0.6, 0.08, 0.08, 1.5), pattern) == []


def test_confirmer_ignores_single_wheel_class_by_default() -> None:
    """Tek teker sinifi varsayilan maskede gorevi kesmez."""
    confirmer = StuckConfirmer(5, 1.0, 0.08, 0.08)
    one_wheel = HealthSample(2, r_yaw=0.5)
    assert not confirmer.step(0.0, one_wheel)
    assert not confirmer.step(5.0, one_wheel)
