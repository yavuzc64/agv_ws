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

from plc_driver.light_logic import Light, parse_light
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
