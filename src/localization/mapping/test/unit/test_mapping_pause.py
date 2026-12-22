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

"""mapping_pause saf islevlerinin birim testleri."""

from mapping.mapping_pause import needs_toggle, state_name


def test_state_name() -> None:
    """Duraklatma bilgisi /mapping/state degerine cevrilir."""
    assert state_name(True) == 'paused'
    assert state_name(False) == 'mapping'
    assert state_name(None) == 'unknown'


def test_needs_toggle() -> None:
    """Yalniz durumlar farkliysa cevirme gerekir."""
    assert needs_toggle(False, True)
    assert not needs_toggle(True, True)
