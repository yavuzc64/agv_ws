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

"""Kurtarma denemesi olcumunu denetler (ROS gerekmez)."""

from agv_manager.core.recovery_trial import describe, RecoveryTrial


def test_rocking_reports_net_peak_and_wheel_path() -> None:
    """Ileri geri harekette net yol kucuk, en buyuk uzaklik ve teker yolu ayri olculur."""
    trial = RecoveryTrial('r4_rock', 0.0)
    for step, (x_m, speed) in enumerate(((0.0, 0.0), (0.1, 0.4), (0.2, 0.4), (0.05, -0.4))):
        trial.add(0.25 * step, x_m, 0.0, 0.0, speed, step == 3)
    summary = trial.summary(1.0)
    assert summary['net_m'] == 0.05 and summary['max_m'] == 0.2
    assert summary['peak_mps'] == 0.4 and summary['wheel_path_m'] == 0.3
    assert summary['blocked_s'] == 0.25
    assert 'tepe hiz 0.40' in describe(summary)


def test_missing_odometry_is_reported() -> None:
    """Hic ornek gelmediyse olcum yok denir."""
    summary = RecoveryTrial('r1_retry', 0.0).summary(2.0)
    assert not summary['has_data'] and 'odometri yok' in describe(summary)
