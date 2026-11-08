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

"""Isik mantiginin ROS'suz testleri: surus profili, haritalama profili, animasyonlar."""

from gamepad_udp_sender.light_logic import (
    blink, breathe, choose_color, MAPPING_ACTIVE, MAPPING_PAUSED, MAPPING_UNKNOWN, OFF, Palette)

PALETTE = Palette(disabled=(255, 0, 0), enabled=(0, 255, 0), boost=(160, 0, 255),
                  mapping=(0, 255, 180), paused=(255, 110, 0), unknown=(255, 0, 200),
                  breath_period_s=2.0, breath_min=0.2, blink_hz=4.0, pending_blink_hz=8.0)


def test_drive_profile_without_mapping_session() -> None:
    """Haritalama oturumu yoksa eski kirmizi/yesil/mor davranisi surer."""
    assert choose_color(False, False, None, None, 0.0, PALETTE) == (255, 0, 0)
    assert choose_color(True, False, None, None, 0.0, PALETTE) == (0, 255, 0)
    assert choose_color(True, True, None, None, 0.0, PALETTE) == (160, 0, 255)


def test_driving_off_is_red_in_every_mapping_state() -> None:
    """Haritalama profilinde surus kapaliyken her durumda kirmizi yanar."""
    for state in (MAPPING_ACTIVE, MAPPING_PAUSED, MAPPING_UNKNOWN):
        for now_s in (0.0, 0.3, 1.0):
            assert choose_color(False, False, state, MAPPING_PAUSED, now_s, PALETTE) == \
                (255, 0, 0)


def test_mapping_breathes_between_min_and_full() -> None:
    """Haritaliyorken renk yarim periyotta tam, periyot basinda en dusuk parlakliktadir."""
    assert choose_color(True, False, MAPPING_ACTIVE, None, 1.0, PALETTE) == (0, 255, 180)
    assert choose_color(True, False, MAPPING_ACTIVE, None, 0.0, PALETTE) == (0, 51, 36)
    assert breathe((100, 100, 100), 0.5, 2.0, 0.0) == (50, 50, 50)


def test_paused_is_steady_and_boost_does_not_change_it() -> None:
    """Duraklatilmisken renk sabittir; turbo rengi degistirmez."""
    for now_s in (0.0, 0.13, 0.77):
        assert choose_color(True, True, MAPPING_PAUSED, None, now_s, PALETTE) == (255, 110, 0)


def test_unknown_blinks() -> None:
    """Durum bilinmiyorken renk 4 Hz yanip soner."""
    assert choose_color(True, False, MAPPING_UNKNOWN, None, 0.0, PALETTE) == (255, 0, 200)
    assert choose_color(True, False, MAPPING_UNKNOWN, None, 0.15, PALETTE) == OFF
    assert choose_color(True, False, 'garbage', None, 0.0, PALETTE) == (255, 0, 200)


def test_pending_request_blinks_target_colour() -> None:
    """Cevap beklenirken hedef durumun rengi hizli yanip soner."""
    assert choose_color(True, False, MAPPING_ACTIVE, MAPPING_PAUSED, 0.0, PALETTE) == \
        (255, 110, 0)
    assert choose_color(True, False, MAPPING_ACTIVE, MAPPING_PAUSED, 0.07, PALETTE) == OFF
    assert choose_color(True, False, MAPPING_PAUSED, MAPPING_ACTIVE, 0.0, PALETTE) == \
        (0, 255, 180)


def test_blink_half_period_on() -> None:
    """Yanip sonme periyodun ilk yarisinda acik, ikinci yarisinda kapalidir."""
    assert blink((1, 2, 3), 0.0, 1.0) == (1, 2, 3)
    assert blink((1, 2, 3), 0.6, 1.0) == OFF
