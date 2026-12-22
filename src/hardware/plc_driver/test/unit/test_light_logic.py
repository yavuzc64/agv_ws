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

"""light_logic birim testleri."""

from plc_driver.light_logic import BuzzerPulse, Light, parse_light
import pytest


@pytest.mark.parametrize('text, expected', [
    ('red', Light(True, False, False)),
    ('green', Light(False, True, False)),
    ('blue', Light(False, False, True)),
    ('white', Light(True, True, True)),
    ('off', Light(False, False, False)),
    ('  Red+GREEN ', Light(True, True, False)),
    ('white+red', Light(True, True, True)),
])
def test_parse_light_valid(text: str, expected: Light) -> None:
    """Gecerli adlar beklenen cikis durumuna cevrilir."""
    assert parse_light(text) == expected


@pytest.mark.parametrize('text', ['', 'purple', 'red+', 'off+red', 'red,green'])
def test_parse_light_invalid(text: str) -> None:
    """Bos, bilinmeyen ya da off ile birlesen komut ValueError verir."""
    with pytest.raises(ValueError):
        parse_light(text)


def test_buzzer_sounds_then_sleeps_while_requested() -> None:
    """Istek surerken 3 s calar, 7 s susar, sonra yeni tura baslar."""
    pulse = BuzzerPulse(3.0, 7.0)
    samples = [pulse.sample(True, t) for t in (100.0, 102.9, 103.0, 109.9, 110.0, 112.9, 113.0)]
    assert samples == [True, True, False, False, True, True, False]


def test_buzzer_rerequest_cannot_skip_sleep() -> None:
    """Istek kapanip hemen acilirsa susma suresi bitmeden yeniden calmaz."""
    pulse = BuzzerPulse(3.0, 7.0)
    assert pulse.sample(True, 0.0)
    assert not pulse.sample(False, 1.0)
    assert pulse.sample(True, 2.0)
    assert not pulse.sample(True, 4.0)
    assert not pulse.sample(False, 5.0)
    assert not pulse.sample(True, 6.0)
    assert pulse.sample(True, 10.0)
