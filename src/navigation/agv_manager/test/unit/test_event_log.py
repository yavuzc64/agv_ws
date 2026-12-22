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

"""Karar gunlugu ve son kurtarma kaydini denetler (ROS gerekmez)."""

from pathlib import Path

from agv_manager.core.event_log import DecisionLog, RecoveryEntry, RecoveryHistory


def make_entry(index: int) -> RecoveryEntry:
    """Numarali bir kurtarma kaydi uretir."""
    return RecoveryEntry(100.0 + index, f'BOXED_IN{index}', 'task', 'kat0', '0', 1.0, 2.0, 0.5)


def test_decision_log_keeps_only_latest_entries() -> None:
    """Halka bellek kapasiteyi asinca en eskileri atar ve sirayi korur."""
    log = DecisionLog(capacity=3)
    for index in range(5):
        log.add(float(index), 'task', f'karar {index}')
    assert [entry.text for entry in log.entries()] == ['karar 2', 'karar 3', 'karar 4']


def test_recovery_history_keeps_three_newest_first(tmp_path: Path) -> None:
    """Son 3 kurtarma tutulur, en yenisi basta."""
    history = RecoveryHistory(str(tmp_path / 'r.json'))
    for index in range(5):
        history.add(make_entry(index))
    assert [entry.reason for entry in history.entries()] == ['BOXED_IN4', 'BOXED_IN3', 'BOXED_IN2']


def test_recovery_history_survives_restart(tmp_path: Path) -> None:
    """Dosyadan yeniden yuklenince kayitlar ve konumlar korunur."""
    path = str(tmp_path / 'sub' / 'r.json')
    RecoveryHistory(path).add(make_entry(1))
    restored = RecoveryHistory(path).entries()
    assert restored == [make_entry(1)]


def test_recovery_history_ignores_corrupt_file(tmp_path: Path) -> None:
    """Bozuk dosya bos gecmisle baslar ve yeni kayit yazilabilir."""
    path = tmp_path / 'r.json'
    path.write_text('{bozuk')
    history = RecoveryHistory(str(path))
    assert history.entries() == []
    history.add(make_entry(0))
    assert len(RecoveryHistory(str(path)).entries()) == 1


def test_unknown_position_is_kept_as_none(tmp_path: Path) -> None:
    """Konumu bilinmeyen kayit None olarak saklanir ve geri okunur."""
    path = str(tmp_path / 'r.json')
    RecoveryHistory(path).add(RecoveryEntry(1.0, 'STUCK', 'operator', 'kat0', '0'))
    entry = RecoveryHistory(path).entries()[0]
    assert entry.x_m is None and entry.source == 'operator'
