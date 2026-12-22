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

"""Gecit rotasi secimini denetler (ROS gerekmez)."""

from dataclasses import dataclass
import math

from agv_manager.core.gate_route import axis_coordinates, is_in_room, plan_crossing
import pytest


@dataclass
class FakeGate:
    """map_bundle.Gate'in gerekli alanlari."""

    gate_id: str = 'kapi'
    name: str = 'Kapi'
    end_a: tuple = (0.0, 0.0, 0.0)
    end_b: tuple = (1.0, 0.0, 0.0)
    room_side: str = 'b'
    reach_m: float = 3.0
    lateral_m: float = 2.0


def test_axis_coordinates_sign_convention() -> None:
    """Boyuna B tarafinda, yanal solda pozitiftir; orijin A ile B'nin ortasidir."""
    gate = FakeGate()
    assert axis_coordinates((0.5, 0.0), gate.end_a, gate.end_b) == pytest.approx((0.0, 0.0))
    assert axis_coordinates((2.0, 0.5), gate.end_a, gate.end_b) == pytest.approx((1.5, 0.5))
    assert axis_coordinates((-1.0, -0.3), gate.end_a, gate.end_b) == pytest.approx((-1.5, -0.3))


def test_room_region_is_one_sided_and_bounded() -> None:
    """Oda bolgesi yalniz oda tarafindadir ve reach ile lateral ile sinirlidir."""
    gate = FakeGate()
    assert is_in_room((2.0, 0.0), gate)
    assert not is_in_room((-2.0, 0.0), gate)       # koridor tarafi
    assert not is_in_room((6.0, 0.0), gate)        # reach disi
    assert not is_in_room((2.0, 2.5), gate)        # lateral disi
    assert is_in_room((-2.0, 0.0), FakeGate(room_side='a'))


def test_entering_room_goes_from_a_to_b() -> None:
    """Hedef odadaysa ve robot disardaysa giris A, cikis B olur; yon B'ye bakar."""
    crossing = plan_crossing((-5.0, 1.0), (2.0, 0.2), [FakeGate()])
    assert crossing is not None and crossing.is_entering
    assert crossing.entry[:2] == (0.0, 0.0) and crossing.exit_pose[:2] == (1.0, 0.0)
    assert crossing.entry[2] == pytest.approx(0.0) and crossing.exit_pose[2] == pytest.approx(0.0)


def test_leaving_room_goes_from_b_to_a_with_reversed_heading() -> None:
    """Robot odadaysa ve hedef disindaysa giris B, cikis A; yon A'ya bakar (pi)."""
    crossing = plan_crossing((2.0, 0.0), (-6.0, 0.0), [FakeGate()])
    assert crossing is not None and not crossing.is_entering
    assert crossing.entry[:2] == (1.0, 0.0) and crossing.exit_pose[:2] == (0.0, 0.0)
    assert abs(crossing.entry[2]) == pytest.approx(math.pi)


def test_room_side_a_swaps_direction() -> None:
    """Oda A tarafindaysa odaya giris B'den yapilir."""
    crossing = plan_crossing((5.0, 0.0), (-2.0, 0.0), [FakeGate(room_side='a')])
    assert crossing is not None and crossing.is_entering
    assert crossing.entry[:2] == (1.0, 0.0)


def test_no_crossing_when_both_inside_or_both_outside() -> None:
    """Ayni tarafta kalan baslangic ve hedef gecit gerektirmez; gecit yoksa da None."""
    gate = FakeGate()
    assert plan_crossing((2.0, 0.0), (2.5, 0.3), [gate]) is None
    assert plan_crossing((-5.0, 0.0), (-8.0, 3.0), [gate]) is None
    assert plan_crossing((-5.0, 0.0), (2.0, 0.0), []) is None


def test_first_matching_gate_is_chosen() -> None:
    """Birden fazla gecitte ilk eslesen secilir."""
    other = FakeGate(gate_id='ikinci', end_a=(20.0, 0.0, 0.0), end_b=(21.0, 0.0, 0.0))
    crossing = plan_crossing((10.0, 0.0), (22.5, 0.0), [FakeGate(), other])
    assert crossing is not None and crossing.gate_id == 'ikinci'


def _gate_with_polygon() -> FakeGate:
    """Uretir: A (0,0) ve B (1,0) arasinda, kapiyi saran 0.4 x 1.2 m bolgeli gecit."""
    gate = FakeGate()
    gate.polygon = [[0.3, -0.6], [0.7, -0.6], [0.7, 0.6], [0.3, 0.6]]
    return gate


def test_gate_containing_finds_zone() -> None:
    """Robot bolgenin icindeyse gecit bulunur, disindaysa None."""
    from agv_manager.core.gate_route import gate_containing
    gate = _gate_with_polygon()
    assert gate_containing((0.5, 0.1), [gate]) is gate
    assert gate_containing((2.0, 0.1), [gate]) is None


def test_exit_goes_forward_to_the_end_robot_faces() -> None:
    """Kapinin ortasindaki robot, baktigi uca ileri cikar."""
    from agv_manager.core.gate_route import plan_exit
    gate = _gate_with_polygon()
    forward_b = plan_exit((0.5, 0.1, 0.1), gate)
    assert forward_b.end_name == 'b' and not forward_b.is_reverse
    assert forward_b.from_point == pytest.approx((0.5, 0.0)) and forward_b.to_point == (1.0, 0.0)
    forward_a = plan_exit((0.5, -0.1, math.pi - 0.2), gate)
    assert forward_a.end_name == 'a' and not forward_a.is_reverse


def test_exit_reverses_to_the_much_nearer_end() -> None:
    """A'ya cok yakin ve B'ye bakan robot, geri gidis cezasina ragmen A'ya geri cikar."""
    from agv_manager.core.gate_route import plan_exit
    gate = _gate_with_polygon()
    exit_plan = plan_exit((0.2, 0.0, 0.0), gate)
    assert exit_plan.end_name == 'a' and exit_plan.is_reverse
    # B'ye yakinsa ileri B'ye gider
    assert not plan_exit((0.7, 0.0, 0.0), gate).is_reverse


def test_exit_requires_alignment_with_the_axis() -> None:
    """Eksene dik duran robot icin pivotsuz cikis yoktur: None."""
    from agv_manager.core.gate_route import plan_exit
    assert plan_exit((0.5, 0.0, math.pi / 2), _gate_with_polygon()) is None
