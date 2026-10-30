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

"""Isaretlerden poz hesabi (marks) ve `?` ile aci olcersiz giris akisinin birim testleri."""

import math
from typing import List, Tuple

from odom_calibration import marks, prompts
import pytest

TRACK = 0.60


def marks_for_pose(x: float, y: float, yaw: float) -> Tuple[marks.Point, marks.Point]:
    """Verilen arac pozu icin B_sol ve B_sag koordinatlarini uretir (A isaretleri y ekseninde)."""
    half = TRACK / 2.0
    left = (x - half * math.sin(yaw), y + half * math.cos(yaw))
    right = (x + half * math.sin(yaw), y - half * math.cos(yaw))
    return left, right


def scripted(answers: List[str]):
    """Sirayla cevap veren sahte girdi okuyucu ile yazdirilanlari toplayan yazici dondurur."""
    it = iter(answers)
    log: List[str] = []
    return (lambda _p: next(it)), log.append, log


@pytest.mark.parametrize('x,y,yaw_deg', [
    (4.0, 0.03, 1.2), (-4.0, -0.02, -0.8), (0.12, -0.05, 4.0), (-0.07, 0.04, -170.0),
    (0.0, 0.0, 90.0)])
def test_pose_round_trip(x: float, y: float, yaw_deg: float) -> None:
    """Bilinen bir pozdan uretilen isaretler ayni pozu geri verir."""
    left, right = marks_for_pose(x, y, math.radians(yaw_deg))
    pose = marks.pose_from_marks(TRACK, left, right)
    assert pose.x_m == pytest.approx(x) and pose.y_m == pytest.approx(y)
    assert pose.heading_deg == pytest.approx(yaw_deg)
    assert pose.center_shift_m == pytest.approx(math.hypot(x, y))
    assert pose.track_mismatch_m == pytest.approx(0.0, abs=1e-9)
    assert pose.is_consistent


def test_heading_error_under_one_degree_with_two_millimetre_noise() -> None:
    """Serit okuma hatasi (2 mm) yonde bir dereceden az hata yapar."""
    left, right = marks_for_pose(0.1, -0.04, math.radians(6.0))
    noisy_left = (left[0] + 0.002, left[1] - 0.002)
    noisy_right = (right[0] - 0.002, right[1] + 0.002)
    pose = marks.pose_from_marks(TRACK, noisy_left, noisy_right)
    assert abs(pose.heading_deg - 6.0) < 1.0


def test_wrong_reading_is_flagged() -> None:
    """Bir isaret 3 cm yanlis okunursa tutarsizlik uyarisi cikar."""
    left, right = marks_for_pose(0.1, 0.0, 0.0)
    pose = marks.pose_from_marks(TRACK, (left[0], left[1] + 0.03), right)
    assert not pose.is_consistent
    text = '\n'.join(marks.describe(TRACK, (left[0], left[1] + 0.03), right, pose))
    assert 'DIKKAT' in text and 'Kontrol TAMAM' not in text


def test_coincident_marks_are_rejected() -> None:
    """Ust uste iki isaret yon tanimsiz oldugu icin hata verir."""
    with pytest.raises(ValueError):
        marks.pose_from_marks(TRACK, (1.0, 1.0), (1.0, 1.0))


def test_x_from_wheel_distance() -> None:
    """Tekerlek mesafesi ve y'den x bulunur; imkansiz okuma None doner."""
    assert marks.x_from_wheel_distance(4.0, 0.0, 0.3) == pytest.approx(math.sqrt(16 - 0.09))
    assert marks.x_from_wheel_distance(0.1, 0.5, 0.0) is None


def test_spin_residual_sign_follows_the_spin_direction() -> None:
    """Kalan aci donus yonunde arti, gerisinde kalinca eksi olur."""
    assert marks.spin_residual_deg(8.0, 'ccw') == pytest.approx(8.0)
    assert marks.spin_residual_deg(8.0, 'cw') == pytest.approx(-8.0)
    assert marks.spin_residual_deg(-5.0, 'ccw') == pytest.approx(-5.0)
    assert marks.spin_residual_deg(-5.0, 'cw') == pytest.approx(5.0)


def test_straight_question_mark_derives_x_from_distances() -> None:
    """Duz formda `?` yalnizca |A A| ve iki y sorar; x d_left/d_right'tan turetilir."""
    left, right = marks_for_pose(4.0, 0.03, math.radians(1.0))
    d_left = math.hypot(left[0], left[1] - TRACK / 2.0)
    d_right = math.hypot(right[0], right[1] + TRACK / 2.0)
    inp, say, log = scripted([f'{d_left:.6f}', f'{d_right:.6f}', '?',
                              str(TRACK), f'{left[1]:.6f}', f'{right[1]:.6f}', ''])
    out = prompts.ask_form('straight', inp, say, {'direction': 'forward'})
    assert out['heading_deg'] == pytest.approx(1.0, abs=1e-3)
    assert out['lateral_m'] == pytest.approx(0.03, abs=1e-6)
    assert out['mark_left_x_m'] == pytest.approx(left[0], abs=1e-6)
    assert any('hesaplandi' in line for line in log)


def test_straight_backward_gives_negative_x() -> None:
    """Geri kosuda mesafeler pozitif yazilir, x eksi cikar."""
    left, right = marks_for_pose(-4.0, 0.0, 0.0)
    d = math.hypot(left[0], left[1] - TRACK / 2.0)
    inp, say, _ = scripted([f'{d:.6f}', f'{d:.6f}', '?', str(TRACK), '0,3', '-0,3', ''])
    out = prompts.ask_form('straight', inp, say, {'direction': 'backward'})
    assert out['mark_left_x_m'] == pytest.approx(-4.0, abs=1e-3)
    assert out['heading_deg'] == pytest.approx(0.0, abs=1e-3)


def test_question_mark_without_distances_asks_x_directly() -> None:
    """Duz formda mesafeler bos ise `?` x'i de dogrudan sorar."""
    inp, say, _ = scripted(['', '', '?', str(TRACK), '4,0', '0,3', '4,0', '-0,3', ''])
    out = prompts.ask_form('straight', inp, say, {'direction': 'forward'})
    assert out['lateral_m'] == pytest.approx(0.0) and out['heading_deg'] == pytest.approx(0.0)


def test_spin_question_mark_fills_signed_residual_and_center_shift() -> None:
    """Donus formunda `?` kalan acuyi (isaretli) ve merkez kaymasini doldurur."""
    left, right = marks_for_pose(0.02, -0.01, math.radians(-5.0))
    inp, say, log = scripted(['2', '?', str(TRACK), f'{left[0]:.6f}', f'{left[1]:.6f}',
                              f'{right[0]:.6f}', f'{right[1]:.6f}', ''])
    out = prompts.ask_form('spin', inp, say, {'direction': 'ccw'})
    assert out['full_turns'] == 2
    assert out['residual_deg'] == pytest.approx(-5.0, abs=1e-3)
    assert out['center_shift_m'] == pytest.approx(math.hypot(0.02, -0.01), abs=1e-6)
    assert any('gerisindeyse' in line for line in log)


def test_square_question_mark_fills_all_three_fields_once() -> None:
    """Kare formunda `?` x, y ve yonu birlikte doldurur; sonrakiler yeniden sorulmaz."""
    left, right = marks_for_pose(0.08, -0.06, math.radians(3.0))
    inp, say, _ = scripted(['?', str(TRACK), f'{left[0]:.6f}', f'{left[1]:.6f}',
                            f'{right[0]:.6f}', f'{right[1]:.6f}', 'not'])
    out = prompts.ask_form('square', inp, say, {'direction': 'ccw'})
    assert (out['x_m'], out['y_m']) == (pytest.approx(0.08), pytest.approx(-0.06))
    assert out['heading_deg'] == pytest.approx(3.0, abs=1e-3) and out['note'] == 'not'


def test_question_mark_without_track_falls_back_to_manual_entry() -> None:
    """|A_sol A_sag| girilmezse hesap yapilmaz ve alan elle sorulmaya devam eder."""
    inp, say, log = scripted(['?', '', '0,05', '0,02', '1,5', ''])
    out = prompts.ask_form('square', inp, say, {'direction': 'ccw'})
    assert out['x_m'] == 0.05 and out['y_m'] == 0.02 and out['heading_deg'] == 1.5
    assert any('hesaplanamadi' in line for line in log)
    assert not any(k.startswith('mark_') for k in out)


def test_plain_entry_is_unchanged_by_the_helper() -> None:
    """`?` kullanilmazsa cevaplar eskisi gibi alinir ve mark_* alani eklenmez."""
    inp, say, _ = scripted(['3,95', '3,96', '0,5', '0,01', ''])
    out = prompts.ask_form('straight', inp, say)
    assert out['d_left'] == 3.95 and out['heading_deg'] == 0.5
    assert not any(k.startswith('mark_') for k in out)
