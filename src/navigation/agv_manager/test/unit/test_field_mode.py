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

"""Alan modu karar mantigini denetler (ROS gerekmez)."""

from agv_manager.core.field_mode import (
    FieldInputs, FieldMode, FieldModeConfig, FieldModeController, is_in_any_polygon,
    is_point_in_polygon)

CONFIG = FieldModeConfig(pivot_release_s=1.0, pivot_max_s=10.0)


def make_inputs(plc_state: str = 'normal', pivot: bool = False, wide: bool = False,
                speed: float = 0.0, navigating: bool = True) -> FieldInputs:
    """Varsayilan degerli girdi uretir."""
    return FieldInputs(plc_state, pivot, wide, speed, navigating)


def make_controller(plc_state: str = 'normal') -> FieldModeController:
    """Onayli modu verilen duruma getirilmis denetleyici uretir."""
    controller = FieldModeController(CONFIG)
    controller.step(0.0, make_inputs(plc_state))
    return controller


def test_starts_restrictive_until_plc_state_known() -> None:
    """PLC durumu gelmeden mod normal istenir, onayli mod FAULT ve tavan normaldir."""
    controller = FieldModeController(CONFIG)
    decision = controller.step(0.0, make_inputs(plc_state=''))
    assert decision.requested is FieldMode.NORMAL and decision.confirmed is FieldMode.FAULT
    assert decision.linear_cap_mps == CONFIG.normal_speed_mps


def test_wide_requested_first_cap_rises_after_confirmation() -> None:
    """Hizli bolgede once genis mod istenir; tavan PLC onayindan sonra yukselir."""
    controller = make_controller('normal')
    decision = controller.step(1.0, make_inputs('normal', wide=True))
    assert decision.requested is FieldMode.WIDE
    assert decision.linear_cap_mps == CONFIG.normal_speed_mps
    decision = controller.step(1.1, make_inputs('switching', wide=True))
    assert decision.linear_cap_mps == CONFIG.normal_speed_mps
    decision = controller.step(2.2, make_inputs('wide', wide=True))
    assert decision.confirmed is FieldMode.WIDE and decision.linear_cap_mps == 0.60


def test_cap_drops_first_then_field_shrinks_when_slow_enough() -> None:
    """Bolgeden cikinca tavan hemen duser; alan hiz inene kadar genis kalir."""
    controller = make_controller('wide')
    controller.step(1.0, make_inputs('wide', wide=True, speed=0.55))
    decision = controller.step(2.0, make_inputs('wide', wide=False, speed=0.55))
    assert decision.requested is FieldMode.WIDE
    assert decision.linear_cap_mps == CONFIG.normal_speed_mps
    decision = controller.step(3.0, make_inputs('wide', wide=False, speed=0.44))
    assert decision.requested is FieldMode.WIDE
    decision = controller.step(4.0, make_inputs('wide', wide=False, speed=0.43))
    assert decision.requested is FieldMode.NORMAL


def test_pivot_opens_only_when_linear_speed_is_zero() -> None:
    """Pivot istegi, dogrusal hiz yuksekken bekler; hiz inince pivot modu istenir."""
    controller = make_controller('normal')
    decision = controller.step(1.0, make_inputs(pivot=True, speed=0.2))
    assert decision.requested is FieldMode.NORMAL
    decision = controller.step(1.1, make_inputs(pivot=True, speed=0.01))
    assert decision.requested is FieldMode.PIVOT
    assert decision.confirmed is FieldMode.NORMAL


def test_pivot_cap_is_zero_once_confirmed() -> None:
    """Pivot onaylaninca dogrusal tavan 0 olur."""
    controller = make_controller('normal')
    controller.step(1.0, make_inputs(pivot=True))
    decision = controller.step(2.2, make_inputs('pivot', pivot=True))
    assert decision.confirmed is FieldMode.PIVOT and decision.linear_cap_mps == 0.0


def test_pivot_is_held_briefly_then_released() -> None:
    """Pivot istegi kesilince pivot_release_s kadar korunur, sonra normale doner."""
    controller = make_controller('normal')
    controller.step(1.0, make_inputs(pivot=True))
    controller.step(2.0, make_inputs('pivot', pivot=True))
    assert controller.step(2.5, make_inputs('pivot')).requested is FieldMode.PIVOT
    assert controller.step(3.2, make_inputs('pivot')).requested is FieldMode.NORMAL


def test_pivot_timeout_returns_to_normal_and_locks_until_request_drops() -> None:
    """Pivot modu pivot_max_s'yi asarsa normale doner; istek kesilene kadar yeniden acilmaz."""
    controller = make_controller('normal')
    controller.step(1.0, make_inputs(pivot=True))
    controller.step(5.0, make_inputs('pivot', pivot=True))
    decision = controller.step(12.0, make_inputs('pivot', pivot=True))
    assert decision.requested is FieldMode.NORMAL and 'zaman asimi' in decision.reason
    assert controller.step(13.0, make_inputs('normal', pivot=True)).requested is FieldMode.NORMAL
    controller.step(14.0, make_inputs('normal', pivot=False))
    assert controller.step(15.0, make_inputs('normal', pivot=True)).requested is FieldMode.PIVOT


def test_fault_forces_normal_and_normal_cap() -> None:
    """PLC hatasinda mod normal istenir; genis mod ve pivot modu kullanilmaz."""
    controller = make_controller('wide')
    decision = controller.step(1.0, make_inputs('fault:PLC baglantisi yok', wide=True, pivot=True))
    assert decision.requested is FieldMode.NORMAL and decision.confirmed is FieldMode.FAULT
    assert decision.linear_cap_mps == CONFIG.normal_speed_mps


def test_not_navigating_forces_normal() -> None:
    """Otonom surus yokken (manuel, yardim, bosta) mod normale doner."""
    controller = make_controller('pivot')
    controller.step(1.0, make_inputs('pivot', pivot=True))
    decision = controller.step(1.1, make_inputs('pivot', pivot=True, navigating=False))
    assert decision.requested is FieldMode.NORMAL


def test_wide_can_be_disabled() -> None:
    """wide_enabled false iken hizli bolgede de genis mod istenmez."""
    controller = FieldModeController(FieldModeConfig(wide_enabled=False))
    controller.step(0.0, make_inputs('normal'))
    assert controller.step(1.0, make_inputs('normal', wide=True)).requested is FieldMode.NORMAL


def test_point_in_polygon() -> None:
    """Isin atma yontemi kare icinde ve disinda dogru cevap verir."""
    square = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]
    assert is_point_in_polygon(1.0, 1.0, square)
    assert not is_point_in_polygon(3.0, 1.0, square)
    assert is_in_any_polygon(1.0, 1.0, [[[5, 5], [6, 5], [6, 6]], square])
    assert not is_in_any_polygon(9.0, 9.0, [square])
