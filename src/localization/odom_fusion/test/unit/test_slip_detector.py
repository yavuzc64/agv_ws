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

"""SlipDetector ve mean_between birim testleri (ROS gerekmez)."""

import math

from odom_fusion.slip_detector import mean_between, SlipDetector
import pytest

STEP_S = 0.02
SIGMA = 0.008


def make(**over: float) -> SlipDetector:
    """Dugum varsayilanlariyla algilayici kurar."""
    args = {'window_mean_sigma': SIGMA, 'window_s': 0.2, 'nis_on': 25.0, 'nis_off': 6.0,
            'hold_off_s': 0.5}
    args.update(over)
    return SlipDetector(**args)


def feed(det: SlipDetector, start_s: float, seconds: float, offset: float = 0.0,
         noise: float = SIGMA) -> float:
    """Sabit adimla fark besler; gurultu belirlenimli sinus dizisidir. Son zamani verir."""
    count = int(round(seconds / STEP_S))
    for i in range(count):
        t = start_s + i * STEP_S
        det.update(t, offset + noise * math.sqrt(2.0) * math.sin(7.0 * i + 0.3 * t))
    return start_s + count * STEP_S


def test_nominal_noise_never_triggers() -> None:
    """Normal gurultu uzun sure patinaj ilan ettirmez."""
    det = make()
    feed(det, 0.0, 120.0)
    assert not det.is_slipping


def test_sustained_offset_triggers_within_window() -> None:
    """Kalici fark bir pencere icinde patinaj ilan edilir."""
    det = make()
    t = feed(det, 0.0, 2.0)
    feed(det, t, 0.4, offset=0.05)
    assert det.is_slipping
    assert det.nis > det.nis_on


def test_single_spike_is_averaged_out() -> None:
    """Tek ornekluk sivri fark ortalamada kaybolur ve patinaj ilan ettirmez."""
    det = make()
    t = feed(det, 0.0, 2.0, noise=0.0)
    det.update(t, 0.1)
    assert not det.is_slipping


def test_hysteresis_holds_until_quiet_for_hold_time() -> None:
    """Fark kesilince patinaj hold_off_s dolana kadar surer, sonra biter."""
    det = make(hold_off_s=0.5)
    t = feed(det, 0.0, 2.0)
    t = feed(det, t, 1.0, offset=0.05)
    assert det.is_slipping
    t = feed(det, t, 0.4, noise=0.0)
    assert det.is_slipping
    feed(det, t, 1.5, noise=0.0)
    assert not det.is_slipping


def test_recovery_timer_restarts_if_offset_returns() -> None:
    """Bitis sayaci, fark geri gelirse sifirlanir."""
    det = make(hold_off_s=0.5)
    t = feed(det, 0.0, 1.0, offset=0.05)
    t = feed(det, t, 0.4, noise=0.0)
    t = feed(det, t, 0.4, offset=0.05)
    t = feed(det, t, 0.4, noise=0.0)
    assert det.is_slipping


def test_negative_offset_also_triggers() -> None:
    """Eksi yonlu fark da patinaj sayilir."""
    det = make()
    feed(det, 0.0, 0.6, offset=-0.05)
    assert det.is_slipping


def test_too_few_samples_do_not_decide() -> None:
    """Penceredeki ornek sayisi az ise karar verilmez."""
    det = make()
    det.update(0.0, 0.5)
    det.update(0.02, 0.5)
    assert not det.is_slipping
    assert det.nis == 0.0


def test_mean_between_uses_half_open_window() -> None:
    """Pencere (start, end] araligidir; bos pencere None verir."""
    samples = [(0.0, 1.0), (1.0, 2.0), (2.0, 4.0)]
    assert mean_between(samples, 0.0, 2.0) == pytest.approx(3.0)
    assert mean_between(samples, 2.0, 3.0) is None


def test_bad_parameters_raise() -> None:
    """Gecersiz parametreler ValueError verir."""
    with pytest.raises(ValueError):
        make(window_mean_sigma=0.0)
    with pytest.raises(ValueError):
        make(nis_off=30.0)
    with pytest.raises(ValueError):
        make(window_s=-1.0)
