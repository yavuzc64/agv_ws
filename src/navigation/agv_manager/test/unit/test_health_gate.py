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

from agv_manager.core.health_gate import (
    HealthSample, is_wheel_untrusted, StuckConfirmer, StuckRules)


def test_wheel_untrusted_needs_class_and_current_residual() -> None:
    """Sinif biti ve anlik artik birlikte gerekir."""
    assert is_wheel_untrusted(HealthSample(4, r_slip=0.2), 0.08, 0.08)
    assert is_wheel_untrusted(HealthSample(2, r_yaw=-0.2), 0.08, 0.08)
    assert is_wheel_untrusted(HealthSample(1, r_stall=0.2), 0.08, 0.08)
    # Alarm surup artik bittiyse ya da yaklasan cisim (negatif slip) ise tutulmaz.
    assert not is_wheel_untrusted(HealthSample(4, r_slip=0.01), 0.08, 0.08)
    assert not is_wheel_untrusted(HealthSample(4, r_slip=-0.5), 0.08, 0.08)
    assert not is_wheel_untrusted(HealthSample(0, r_slip=0.5), 0.08, 0.08)


STALL = HealthSample(1, r_stall=0.3)
BOTH = HealthSample(0, r_yaw=0.05, r_slip=0.3, ref_valid=True, wheel_mps=0.4)
ONE = HealthSample(2, r_yaw=0.5, r_slip=0.38, ref_valid=True, wheel_mps=0.4)


def _run(samples: dict, pattern: str, rules: StuckRules = StuckRules()) -> list:
    """Her karakter 0.1 s; (sira, sinif) olarak onay anlarini dondurur."""
    confirmer = StuckConfirmer(rules)
    confirmed = []
    for index, mark in enumerate(pattern):
        result = confirmer.step(0.1 * index, samples.get(mark, HealthSample()))
        if result:
            confirmed.append((index, result))
    return confirmed


def test_stall_adds_up_interrupted_alarm_inside_window() -> None:
    """Kesintili takilma pencere icinde toplanir; onaydan sonra sayac sifirlanir."""
    assert _run({'x': STALL}, '.xxx..xxx.') == [(8, 1)]
    assert _run({'x': STALL}, '.xxxxxxxx') == [(6, 1)]
    assert _run({'x': STALL}, ('.xx' + '.' * 15) * 4) == []


def test_both_wheel_slip_needs_lidar_and_equal_wheels() -> None:
    """Lidar ilerleme gormuyor ve donme farki kucukse 1 s sonra iki teker onaylanir."""
    assert _run({'x': BOTH}, '.' + 'x' * 14) == [(10, 4)]
    blind = HealthSample(4, r_slip=0.3, wheel_mps=0.4)
    assert _run({'x': blind}, 'x' * 60) == []
    moving = HealthSample(4, r_slip=0.2, ref_valid=True, wheel_mps=0.4)
    assert _run({'x': moving}, 'x' * 60) == []
    slow = HealthSample(4, r_slip=0.1, ref_valid=True, wheel_mps=0.1)
    assert _run({'x': slow}, 'x' * 60) == []


def test_one_wheel_over_bump_does_not_trigger_while_robot_advances() -> None:
    """Tek teker esige cikinca donme farki buyur; robot ilerliyorsa gorev kesilmez."""
    bump = HealthSample(6, r_yaw=0.5, r_slip=0.2, ref_valid=True, wheel_mps=0.4)
    assert _run({'x': bump}, 'x' * 60) == []


def test_no_progress_with_one_wheel_signature_takes_longer() -> None:
    """Donme farki buyukken ilerleme hic yoksa 2.5 s sonra tek teker sinifi verilir."""
    assert _run({'x': ONE}, '.' + 'x' * 30) == [(25, 2)]
    equal = HealthSample(0, r_yaw=0.0, r_slip=0.38, ref_valid=True, wheel_mps=0.4)
    assert _run({'x': equal}, '.' + 'x' * 14) == [(10, 4)]


def test_class_mask_disables_conditions() -> None:
    """Maske disi kosul gorevi kesmez."""
    only_stall = StuckRules(classes=1)
    assert _run({'x': BOTH}, 'x' * 60, only_stall) == []
    assert _run({'x': STALL}, 'x' * 60, StuckRules(classes=4)) == []
