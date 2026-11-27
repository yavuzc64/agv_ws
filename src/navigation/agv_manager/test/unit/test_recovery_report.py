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

"""Karar gunlugu kurtarma metinlerinin testleri."""

from agv_manager.core.health_gate import HealthSample, StuckConfirmer, StuckRules
from agv_manager.core.recovery_report import (
    class_text, health_text, reason_text, RecoveryNarrator, stuck_text)


def test_stuck_text_names_problem_measurement_and_rule():
    """Takilma metni sorunu, olcumu ve saglanan kosulu icerir."""
    confirmer = StuckConfirmer(StuckRules())
    sample = HealthSample(1, 0.25, 0.0, 0.0, False, 0.0)
    confirmed = 0
    for index in range(20):
        confirmed = confirmed or confirmer.step(index * 0.1, sample)
    text = stuck_text(confirmed, sample, confirmer.evidence)
    assert 'teker komutu izlemiyor' in text
    assert 'komut-teker farki 0.25 m/s' in text
    assert 'lidar ilerlemesi yok' in text
    assert 'kosul: komut-teker farki > 0.08' in text


def test_health_text_reports_lidar_speed_and_missing_data():
    """Lidar hizi teker hizindan patinaj artigi cikarilarak verilir; veri yoksa soylenir."""
    text = health_text(HealthSample(6, 0.0, -0.39, 0.19, True, 0.2))
    assert 'tek teker patinaji + iki teker patinaji' in text
    assert 'lidar ilerlemesi 0.01 m/s' in text
    assert health_text(None) == 'saglik: veri yok'
    assert class_text(0) == 'saglikli'


def test_narrator_reports_plan_once_and_failed_step_with_distance():
    """Plan ilk basamakta, yetmeyen basamak olcumuyle bir sonrakinde yazilir."""
    narrator = RecoveryNarrator()
    ladder = [0, 6, 4, 2, 7]
    first = narrator.step(0, ladder, -1.0)
    assert 'plan: R0 dur > R6 tek teker testi > R4 sallama' in first
    assert 'simdi 1/5 R0 dur' in first
    assert narrator.step(0, ladder, -1.0) == ''
    assert 'yetmedi' not in narrator.step(6, ladder, -1.0)
    third = narrator.step(4, ladder, 0.03)
    assert 'R6 tek teker testi yetmedi (lidar 3 cm)' in third
    assert 'simdi 3/5 R4 sallama: geri, ileri, bekle, ileri, ileri' in third
    narrator.reset()
    assert narrator.step(8, [], -1.0).startswith('simdi R8 yerinde donus')


def test_reason_text_says_what_will_be_done():
    """Neden metni yapilacak isi de soyler."""
    assert 'R4 bir kez daha' in reason_text('STUCK', is_last_chance=True)
    assert 'geri cekilme' in reason_text('STUCK', is_path_blocked=True)
    assert 'yerinde donus' in reason_text('BOXED_IN')
    assert reason_text('bilinmeyen') == 'bilinmeyen'
