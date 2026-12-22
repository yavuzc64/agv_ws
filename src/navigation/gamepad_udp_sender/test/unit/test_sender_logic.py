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

"""Kol mantiginin ROS'suz testleri: acma/kapama, olu bolge, eksen yonleri, turbo, haritalama."""

from gamepad_udp_sender.gamepad_device import normalize_axis
from gamepad_udp_sender.sender_logic import (
    apply_deadzone, HOLD, Mapping, next_sequence, SenderState, STOP, trigger_fraction)
import pytest

ENABLE, STOP_BUTTON, THROTTLE, TURN, BOOST = 311, 315, 1, 3, 2
PAUSE, RESUME = 308, 305
MAPPING = Mapping(enable_button=ENABLE, stop_button=STOP_BUTTON, throttle_axis=THROTTLE,
                  turn_axis=TURN, boost_axis=BOOST, mapping_pause_button=PAUSE,
                  mapping_resume_button=RESUME)
REST_AXES = {THROTTLE: 0.0, TURN: 0.0, BOOST: -1.0}


def make_state() -> SenderState:
    """Varsayilan ayarli, bagli bir kol durumu kurar."""
    state = SenderState(MAPPING, deadzone=0.12, boost_threshold=0.5)
    state.on_connect({})
    return state


def press_enable(state: SenderState, axes: dict) -> None:
    """Surus tusuna basip birakir."""
    state.update({ENABLE: 1}, axes)
    state.update({ENABLE: 0}, axes)


def test_starts_disabled_and_sends_no_stick_values() -> None:
    """Surus acilmadan cubuk tam itilse bile STOP gider."""
    state = make_state()
    assert state.update({}, {THROTTLE: -1.0, TURN: 1.0, BOOST: 1.0}) == STOP


def test_enable_button_toggles_on_rising_edge_only() -> None:
    """Basili tutulan tus tek kez acar; ikinci basis kapatir."""
    state = make_state()
    for _ in range(5):
        state.update({ENABLE: 1}, REST_AXES)
    assert state.enabled
    state.update({ENABLE: 0}, REST_AXES)
    assert state.enabled
    press_enable(state, REST_AXES)
    assert not state.enabled


def test_button_held_while_connecting_does_not_enable() -> None:
    """Baglanti aninda basili olan surus tusu acma sayilmaz."""
    state = SenderState(MAPPING, deadzone=0.12, boost_threshold=0.5)
    state.on_connect({ENABLE: 1})
    state.update({ENABLE: 1}, REST_AXES)
    assert not state.enabled
    state.update({ENABLE: 0}, REST_AXES)
    press_enable(state, REST_AXES)
    assert state.enabled


def test_stop_button_and_disconnect_disable() -> None:
    """Durdurma tusu ve kol kaybi surusu kapatir."""
    state = make_state()
    press_enable(state, REST_AXES)
    assert state.update({STOP_BUTTON: 1}, REST_AXES) == STOP
    assert not state.enabled
    press_enable(state, REST_AXES)
    state.on_disconnect()
    assert not state.enabled


def test_stick_directions_match_laptop_sender() -> None:
    """Cubuk yukari ileri (pozitif gaz), saga saga donus (pozitif donus) demektir."""
    state = make_state()
    press_enable(state, REST_AXES)
    command = state.update({}, {THROTTLE: -1.0, TURN: 1.0, BOOST: -1.0})
    assert command.enable
    assert (command.throttle, command.turn, command.boost) == (1000, 1000, False)
    command = state.update({}, {THROTTLE: 1.0, TURN: -1.0, BOOST: -1.0})
    assert (command.throttle, command.turn) == (-1000, -1000)


def test_deadzone_zeroes_small_values_and_rescales() -> None:
    """Olu bolge ici sifir, kenarinda sifirdan baslar, tam itiste 1 olur."""
    assert apply_deadzone(0.1, 0.12) == 0.0
    assert apply_deadzone(0.12, 0.12) == pytest.approx(0.0)
    assert apply_deadzone(-1.0, 0.12) == pytest.approx(-1.0)
    assert apply_deadzone(0.56, 0.12) == pytest.approx(0.5)


def test_boost_needs_half_pressed_trigger() -> None:
    """Turbo tetik yarisindan fazla basilinca acilir."""
    assert trigger_fraction(-1.0) == 0.0
    assert trigger_fraction(1.0) == 1.0
    state = make_state()
    press_enable(state, REST_AXES)
    assert not state.update({}, {BOOST: -0.1}).boost
    assert state.update({}, {BOOST: 0.1}).boost


def test_raw_axis_range_maps_to_unit_range() -> None:
    """Kolun 0..255 ham araligi -1..1 olur; orta nokta (128) olu bolgede kalir."""
    assert normalize_axis(0, 0, 255) == -1.0
    assert normalize_axis(255, 0, 255) == 1.0
    assert abs(normalize_axis(128, 0, 255)) < 0.12
    assert normalize_axis(300, 0, 255) == 1.0


def test_sequence_always_increases() -> None:
    """Saat geri gitse bile sira numarasi artar."""
    assert next_sequence(100, 50) == 101
    assert next_sequence(100, 5000) == 5000


def test_mapping_buttons_request_on_rising_edge_only() -> None:
    """Kare duraklatir, yuvarlak surdurur; basili tutmak tekrar istek uretmez."""
    state = make_state()
    assert state.mapping_request({}) is None
    assert state.mapping_request({PAUSE: 1}) is True
    assert state.mapping_request({PAUSE: 1}) is None
    assert state.mapping_request({}) is None
    assert state.mapping_request({RESUME: 1}) is False
    assert state.mapping_request({RESUME: 1}) is None


def test_mapping_both_buttons_pause_wins() -> None:
    """Iki tus birlikte basilirsa duraklatma istenir."""
    state = make_state()
    assert state.mapping_request({PAUSE: 1, RESUME: 1}) is True
    state = make_state()
    state.mapping_request({PAUSE: 1})
    assert state.mapping_request({PAUSE: 1, RESUME: 1}) is True


def test_mapping_button_held_while_connecting_is_ignored() -> None:
    """Baglanti aninda basili haritalama tusu istek sayilmaz."""
    state = SenderState(MAPPING, deadzone=0.12, boost_threshold=0.5)
    state.on_connect({PAUSE: 1})
    assert state.mapping_request({PAUSE: 1}) is None
    assert state.mapping_request({}) is None
    assert state.mapping_request({PAUSE: 1}) is True


def test_mapping_buttons_do_not_touch_driving() -> None:
    """Haritalama tuslari surusu acmaz ve kapatmaz."""
    state = make_state()
    press_enable(state, REST_AXES)
    state.update({PAUSE: 1}, REST_AXES)
    state.mapping_request({PAUSE: 1})
    assert state.enabled


def test_mapping_buttons_absent_give_no_request() -> None:
    """Tus tanimli degilse istek uretilmez."""
    plain = Mapping(enable_button=ENABLE, stop_button=STOP_BUTTON, throttle_axis=THROTTLE,
                    turn_axis=TURN, boost_axis=BOOST)
    state = SenderState(plain, deadzone=0.12, boost_threshold=0.5)
    state.on_connect({})
    assert state.mapping_request({PAUSE: 1, RESUME: 1}) is None


def make_holding_state() -> SenderState:
    """Kopmada surusu tutan, baglanmis ve surusu acik bir kol durumu kurar."""
    state = SenderState(MAPPING, deadzone=0.12, boost_threshold=0.5, hold_on_link_loss=True)
    state.on_connect({})
    press_enable(state, REST_AXES)
    return state


def test_disconnect_keeps_drive_and_sends_hold_when_enabled() -> None:
    """Tutma acikken kopma surusu kapatmaz; kol yokken HOLD (acik, nota) gider."""
    state = make_holding_state()
    state.on_disconnect()
    assert state.enabled and state.is_held and state.idle_command() == HOLD


def test_reconnect_waits_for_stick_at_rest_before_driving() -> None:
    """Kol donunce cubuk nota gelene kadar sifir, sonra normal surus."""
    state = make_holding_state()
    state.on_disconnect()
    state.on_connect({})
    pushed = {THROTTLE: -1.0, TURN: 0.0, BOOST: -1.0}
    assert state.update({}, pushed) == HOLD
    assert state.update({}, REST_AXES) == HOLD
    assert state.update({}, pushed).throttle > 0


def test_stop_button_after_reconnect_disables_and_hands_over() -> None:
    """Kol donunce Options (kullanici kapatmasi) surusu kapatir; STOP gider."""
    state = make_holding_state()
    state.on_disconnect()
    state.on_connect({})
    assert state.update({STOP_BUTTON: 1}, REST_AXES) == STOP
    assert not state.enabled


def test_disconnect_disables_by_default_and_when_not_enabled() -> None:
    """Varsayilan (tutma kapali) ve surus kapaliyken kopma eski gibi KAPALI birakir."""
    legacy = make_state()
    press_enable(legacy, REST_AXES)
    legacy.on_disconnect()
    assert not legacy.enabled and legacy.idle_command() == STOP
    idle = SenderState(MAPPING, deadzone=0.12, boost_threshold=0.5, hold_on_link_loss=True)
    idle.on_connect({})
    idle.on_disconnect()
    assert idle.idle_command() == STOP
