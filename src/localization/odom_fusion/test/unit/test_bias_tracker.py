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

"""StationaryBiasTracker birim testleri (ROS gerekmez)."""

import math

from odom_fusion.bias_tracker import MAX_STEP_S, StationaryBiasTracker
import pytest

STEP_S = 0.005
TRUE_BIAS = -0.0025


def make(initial: float = 0.0, prior_s: float = 5.0, tau: float = 60.0,
         hold: float = 1.5, deviation: float = 0.02) -> StationaryBiasTracker:
    """Varsayilan parametrelerle izleyici kurar."""
    return StationaryBiasTracker(initial, prior_s, tau, hold, deviation)


def feed(tracker: StationaryBiasTracker, start_s: float, seconds: float, still: bool,
         rate: float = TRUE_BIAS, noise: float = 0.0028) -> float:
    """Sabit adimla olcum besler; gurultu belirlenimli sinus dizisidir. Son zamani verir."""
    count = int(seconds / STEP_S)
    for i in range(count):
        t = start_s + i * STEP_S
        tracker.update(t, rate + noise * math.sin(2399.0 * t) * math.sqrt(2.0), still)
    return start_s + count * STEP_S


def test_converges_to_true_bias_while_still() -> None:
    """Duragan olcumle bias gercek degere yakinsar."""
    tracker = make(initial=0.0, prior_s=5.0, tau=20.0)
    feed(tracker, 0.0, 120.0, still=True)
    assert tracker.bias == pytest.approx(TRUE_BIAS, abs=1.5e-4)


def test_hold_time_blocks_updates_after_stopping() -> None:
    """Durduktan sonra bekleme suresi dolmadan bias degismez."""
    tracker = make(initial=0.0, hold=1.5)
    feed(tracker, 0.0, 1.0, still=True)
    assert tracker.bias == 0.0
    assert not tracker.is_updating


def test_moving_never_updates() -> None:
    """Arac hareket ederken bias guncellenmez."""
    tracker = make(initial=0.001)
    feed(tracker, 0.0, 20.0, still=False, rate=0.5)
    assert tracker.bias == 0.001


def test_motion_restarts_hold_time() -> None:
    """Hareketten sonra bekleme suresi yeniden baslar."""
    tracker = make(initial=0.0, hold=1.5)
    t = feed(tracker, 0.0, 10.0, still=True)
    learned = tracker.bias
    t = feed(tracker, t, 1.0, still=False, rate=0.5)
    feed(tracker, t, 1.0, still=True)
    assert tracker.bias == learned


def test_outlier_reading_is_rejected_and_restarts_hold() -> None:
    """Bias'tan cok sapan okuma (arac itilmis) guncellemeyi reddeder."""
    tracker = make(initial=TRUE_BIAS, deviation=0.02)
    t = feed(tracker, 0.0, 5.0, still=True)
    before = tracker.bias
    t = feed(tracker, t, 2.0, still=True, rate=0.3, noise=0.0)
    assert tracker.bias == before
    assert not tracker.is_updating


def test_stream_gap_restarts_hold_time() -> None:
    """Akis kesilirse bekleme suresi bastan baslar."""
    tracker = make(initial=0.0, hold=1.5)
    t = feed(tracker, 0.0, 5.0, still=True)
    learned = tracker.bias
    tracker.update(t + 5.0 * MAX_STEP_S + 1.0, 0.01, True)
    assert tracker.bias == learned
    assert not tracker.is_updating


def test_time_constant_limits_weight_of_old_data() -> None:
    """Zaman sabiti dolunca bias yeni olcume ustel olarak uyar."""
    tracker = make(initial=0.0, prior_s=1.0, tau=10.0)
    t = feed(tracker, 0.0, 30.0, still=True, rate=-0.002, noise=0.0)
    feed(tracker, t, 30.0, still=True, rate=-0.004, noise=0.0)
    assert tracker.bias == pytest.approx(-0.004, abs=1.5e-4)


def test_bad_parameters_raise() -> None:
    """Gecersiz parametreler ValueError verir."""
    with pytest.raises(ValueError):
        make(prior_s=0.0)
    with pytest.raises(ValueError):
        make(tau=-1.0)
    with pytest.raises(ValueError):
        make(deviation=0.0)
