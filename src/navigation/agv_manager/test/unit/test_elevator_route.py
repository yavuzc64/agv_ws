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

"""elevator_route saf hesaplarini denetler (ROS gerekmez)."""

import math

from agv_manager.core import elevator_route as route
import pytest

SPEEDS = route.SpeedSet(door_mps=0.12, door_retry_mps=0.10, route_mps=0.15, cabin_mps=0.14)


def test_stage_constants_match_action() -> None:
    """Asama sabitleri ElevatorRide.Goal ile ayni olmali."""
    action = pytest.importorskip('agv_nav_msgs.action').ElevatorRide.Goal
    assert (route.STAGE_TO_FRONT, route.STAGE_ENTER_CABIN, route.STAGE_EXIT_CABIN,
            route.STAGE_TO_DOOR) == (action.STAGE_TO_FRONT, action.STAGE_ENTER_CABIN,
                                     action.STAGE_EXIT_CABIN, action.STAGE_TO_DOOR)


def test_segment_count() -> None:
    """Segment sayisi poz sayisinin bir eksigidir; bos ya da tek pozda sifirdir."""
    assert route.segment_count([]) == 0
    assert route.segment_count([(0, 0, 0)]) == 0
    assert route.segment_count([(0, 0, 0), (1, 0, 0), (2, 0, 0)]) == 2


def test_segment_speed_by_kind() -> None:
    """Kabin, kapi girisi, yeniden deneme, kapi cikisi ve ara rota farkli hiz alir."""
    assert route.segment_speed_mps(route.STAGE_ENTER_CABIN, 0, 1, 0, SPEEDS) == 0.14
    assert route.segment_speed_mps(route.STAGE_EXIT_CABIN, 0, 1, 0, SPEEDS) == 0.14
    assert route.segment_speed_mps(route.STAGE_TO_FRONT, 0, 4, 0, SPEEDS) == 0.12
    assert route.segment_speed_mps(route.STAGE_TO_FRONT, 0, 4, 1, SPEEDS) == 0.10
    assert route.segment_speed_mps(route.STAGE_TO_FRONT, 2, 4, 0, SPEEDS) == 0.15
    assert route.segment_speed_mps(route.STAGE_TO_DOOR, 3, 4, 0, SPEEDS) == 0.12
    assert route.segment_speed_mps(route.STAGE_TO_DOOR, 1, 4, 0, SPEEDS) == 0.15


def test_door_entry_and_exit_flags() -> None:
    """Kapi girisi yalniz TO_FRONT ilk segment; cikisi yalniz TO_DOOR son segment."""
    assert route.is_door_entry(route.STAGE_TO_FRONT, 0)
    assert not route.is_door_entry(route.STAGE_TO_FRONT, 1)
    assert not route.is_door_entry(route.STAGE_TO_DOOR, 0)
    assert route.is_door_exit(route.STAGE_TO_DOOR, 3, 4)
    assert not route.is_door_exit(route.STAGE_TO_DOOR, 2, 4)


def test_wrap_and_heading() -> None:
    """Aci (-pi, pi] icine sarilir; yon hedefe dogru olculur."""
    assert route.wrap_angle_rad(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert route.heading_to_rad((1.0, 1.0), (1.0, 3.0)) == pytest.approx(math.pi / 2)
    assert route.heading_to_rad((0.0, 0.0), (-1.0, 0.0)) == pytest.approx(math.pi)


def test_pivot_rate_is_clamped_and_signed() -> None:
    """Donus hizi hatayla orantili, asgari ve azami arasinda, hata yonundedir."""
    assert route.pivot_rate_rad_s(0.02, 0.1, 0.3) == pytest.approx(0.1)
    assert route.pivot_rate_rad_s(-0.2, 0.1, 0.3) == pytest.approx(-0.2)
    assert route.pivot_rate_rad_s(2.0, 0.1, 0.3) == pytest.approx(0.3)


def test_axis_lateral_distance() -> None:
    """Yanal uzaklik eksenden olculur; eksen uzerindeki nokta sifirdir."""
    axis = (1.0, 2.0, math.pi / 2)
    assert route.axis_lateral_m(axis, (1.0, 5.0)) == pytest.approx(0.0)
    assert route.axis_lateral_m(axis, (1.2, 5.0)) == pytest.approx(0.2)
    assert route.axis_lateral_m(axis, (0.7, -4.0)) == pytest.approx(0.3)


def _scan(distance_m: float, angle_rad: float, count: int = 3):
    """Tek isinin (angle_rad) distance_m, kalanlari gecersiz oldugu bir tarama uretir."""
    ranges = [math.inf] * count
    ranges[1] = distance_m
    return ranges, angle_rad - 0.01, 0.01


def test_pivot_clearance_converts_lidar_to_center() -> None:
    """On noktadaki engelin merkeze uzakligi lidar_x kadar artar."""
    ranges, start, step = _scan(0.5, 0.0)
    assert route.pivot_clearance_m(ranges, start, step, 0.02, 30.0, 0.25) == pytest.approx(0.75)


def test_pivot_clearance_behind_lidar_is_closer() -> None:
    """Lidarin arkasindaki (90 derece yan) nokta lidar_x ile birlikte hesaplanir."""
    ranges, start, step = _scan(0.5, math.pi / 2)
    expected = math.hypot(0.25, 0.5)
    assert route.pivot_clearance_m(ranges, start, step, 0.02, 30.0, 0.25) == pytest.approx(
        expected, abs=1e-3)


def test_pivot_clearance_ignores_invalid_and_returns_none_when_empty() -> None:
    """Gecersiz isinlar atlanir; hic gecerli nokta yoksa None."""
    invalid = [math.inf, math.nan, 0.0]
    assert route.pivot_clearance_m(invalid, -0.01, 0.01, 0.02, 30.0, 0.25) is None
    assert route.pivot_clearance_m([], 0.0, 0.01, 0.02, 30.0, 0.25) is None
    ranges = [math.inf, 0.4, 0.9]
    assert route.pivot_clearance_m(ranges, -0.01, 0.01, 0.02, 30.0, 0.0) == pytest.approx(
        0.4, abs=1e-3)


FRONT, CABIN = (1.0, 4.0, math.pi / 2), (1.0, 5.2, math.pi / 2)
DOOR_OUT, DOOR_IN = (3.0, 0.0, math.pi / 2), (3.0, 1.5, math.pi / 2)
VIA = [(3.0, 3.0, 0.0), (2.0, 3.0, 0.0)]


def test_stage_route_to_front_orders_door_via_front() -> None:
    """TO_FRONT: door_out, door_in, ara noktalar, front; eksen kontrolu yok."""
    result = route.stage_route(route.STAGE_TO_FRONT, FRONT, CABIN, DOOR_OUT, DOOR_IN, VIA)
    assert result.poses == [DOOR_OUT, DOOR_IN, *VIA, FRONT]
    assert result.axis_check == [] and result.exit_heading_rad is None


def test_stage_route_to_door_reverses_via_and_checks_door_in_axis() -> None:
    """TO_DOOR: ters sira; eksen kontrolu door_in indeksindedir."""
    result = route.stage_route(route.STAGE_TO_DOOR, FRONT, CABIN, DOOR_OUT, DOOR_IN, VIA)
    assert result.poses == [FRONT, VIA[1], VIA[0], DOOR_IN, DOOR_OUT]
    assert result.poses[result.axis_check[0]] == DOOR_IN
    no_via = route.stage_route(route.STAGE_TO_DOOR, FRONT, CABIN, DOOR_OUT, DOOR_IN)
    assert no_via.poses[no_via.axis_check[0]] == DOOR_IN


def test_stage_route_cabin_stages() -> None:
    """Kabine giris front -> cabin; cikis cabin -> front ve yon front'a bakar."""
    assert route.stage_route(route.STAGE_ENTER_CABIN, FRONT, CABIN).poses == [FRONT, CABIN]
    exit_route = route.stage_route(route.STAGE_EXIT_CABIN, FRONT, CABIN)
    assert exit_route.poses == [CABIN, FRONT]
    assert exit_route.exit_heading_rad == pytest.approx(-math.pi / 2)


def test_stage_route_rejects_door_stage_without_door_points_and_unknown_stage() -> None:
    """Odasiz katta kapi asamalari ve bilinmeyen asama hata verir."""
    with pytest.raises(ValueError):
        route.stage_route(route.STAGE_TO_FRONT, FRONT, CABIN)
    with pytest.raises(ValueError):
        route.stage_route(route.STAGE_TO_DOOR, FRONT, CABIN, DOOR_OUT)
    with pytest.raises(ValueError):
        route.stage_route(9, FRONT, CABIN)


def test_pivot_clearance_skips_own_body_and_uses_rank() -> None:
    """Govde karesi icindeki noktalar atlanir; kalanlardan istenen sira alinir."""
    self_hit = (0.16, math.radians(-132.0))
    wall = (0.30, 0.0)
    for distance_m, angle_rad in (self_hit,):
        ranges, start, step = _scan(distance_m, angle_rad)
        assert route.pivot_clearance_m(ranges, start, step, 0.02, 30.0, 0.25, 0.30) is None
    ranges, start, step = _scan(*wall)
    assert route.pivot_clearance_m(
        ranges, start, step, 0.02, 30.0, 0.25, 0.30) == pytest.approx(0.55, abs=1e-3)
    ranges = [0.2, 0.3, 0.4]
    assert route.pivot_clearance_m(
        ranges, -0.001, 0.001, 0.02, 30.0, 0.25, 0.30, 3) == pytest.approx(0.65, abs=1e-3)


def test_cabin_enter_speed_is_separate() -> None:
    """Giris hizi ayri verilir; cikis cabin_mps kalir."""
    speeds = route.SpeedSet(0.12, 0.10, 0.15, 0.15, 0.30)
    assert route.segment_speed_mps(route.STAGE_ENTER_CABIN, 0, 1, 0, speeds) == 0.30
    assert route.segment_speed_mps(route.STAGE_EXIT_CABIN, 0, 1, 0, speeds) == 0.15


def test_pivot_clearance_skips_beams_beyond_bearing_limit() -> None:
    """Aci sinirinin disindaki isin bosluk hesabina katilmaz."""
    ranges, start, step = _scan(0.37, math.radians(-120.0))
    assert route.pivot_nearest_point(
        ranges, start, step, 0.02, 30.0, 0.25, 0.30) is not None
    assert route.pivot_nearest_point(
        ranges, start, step, 0.02, 30.0, 0.25, 0.30, 1, math.radians(118.0)) is None


def test_has_arrived_accepts_close_or_slightly_passed_target() -> None:
    """Hedefin yakini ya da az otesi varis sayilir; geride ve cok otede sayilmaz."""
    start, target = (0.0, 0.0), (2.0, 0.0)
    assert route.has_arrived((1.92, 0.0), start, target, 0.10, 0.15)
    assert route.has_arrived((2.12, 0.0), start, target, 0.10, 0.15)
    assert not route.has_arrived((1.88, 0.0), start, target, 0.10, 0.15)
    assert not route.has_arrived((2.30, 0.0), start, target, 0.10, 0.15)
