import math

import pytest

from udp_teleop.teleop_logic import Params, Teleop, clamp, shape, to_twist, wheel_speeds


def old_targets(throttle, turn, boost):
    """The mixing of the old robot_alici.py (SWAP_MOTORS=True), in its -1000..1000 units."""
    base, boost_factor, hard, turn_factor = 200, 2.0, 400, 0.5
    t, u = shape(throttle / 1000.0), shape(turn / 1000.0)
    u *= 1.0 - (1.0 - turn_factor) * abs(t)
    left, right = clamp(t + u, -1, 1), clamp(t - u, -1, 1)
    left, right = right, left
    scale = min(base * (boost_factor if boost else 1.0), hard)
    return left * scale, right * scale          # (M1, M2)


@pytest.mark.parametrize("boost", [False, True])
@pytest.mark.parametrize("t", [-1000, -600, -100, 0, 250, 700, 1000])
@pytest.mark.parametrize("u", [-1000, -300, 0, 40, 500, 1000])
def test_mix_matches_old_script(t, u, boost):
    p = Params(normal_speed=0.25, boost_factor=2.0, hard_limit=0.5)
    vl, vr = wheel_speeds(t, u, boost, p)
    m1, m2 = old_targets(t, u, boost)
    # channel 1 is the right wheel, channel 2 the left one; 200 units = normal speed
    assert vr == pytest.approx(m1 / 200 * 0.25, abs=1e-12)
    assert vl == pytest.approx(m2 / 200 * 0.25, abs=1e-12)


def test_directions():
    p = Params()
    assert wheel_speeds(1000, 0, False, p) == (0.40, 0.40)
    assert wheel_speeds(-1000, 0, False, p) == (-0.40, -0.40)
    vl, vr = wheel_speeds(0, 1000, False, p)         # stick right: clockwise spin
    assert vl > 0 > vr
    v, w = to_twist(vl, vr, p.track_width)
    assert v == pytest.approx(0.0) and w < 0         # REP-103: clockwise is negative


def test_twist_roundtrip_is_independent_of_track_width_for_wheel_speeds():
    for track in (0.3, 0.5, 0.9):
        v, w = to_twist(0.1, 0.2, track)
        assert v - w * track / 2 == pytest.approx(0.1)
        assert v + w * track / 2 == pytest.approx(0.2)


def test_boost_and_hard_limit():
    p = Params(normal_speed=0.40, boost_factor=2.0, hard_limit=0.80)
    assert wheel_speeds(1000, 0, True, p) == (0.80, 0.80)
    with pytest.raises(ValueError):
        Teleop(Params(normal_speed=0.40, boost_factor=2.0, hard_limit=0.60))


def test_turn_is_softened_when_fast_and_nan_is_zero():
    p = Params()
    vl, vr = wheel_speeds(1000, 1000, False, p)
    assert vl == pytest.approx(0.40) and vr == pytest.approx(0.20)
    assert wheel_speeds(float("nan"), float("nan"), False, p) == (0.0, 0.0)


def make():
    return Teleop(Params(timeout=0.25, arm_threshold=50))


def test_must_see_stick_at_rest_before_driving():
    tp = make()
    tp.on_packet(0.0, 1, True, False, 800, 0)          # enabled but stick pushed: not armed
    assert tp.command(0.01)[2] == "DISARMED"
    assert tp.command(0.01)[:2] == (0.0, 0.0)
    tp.on_packet(0.02, 2, True, False, 10, -20)        # at rest: arms
    assert tp.command(0.03)[2] == "READY"
    tp.on_packet(0.04, 3, True, False, 1000, 0)
    v, w, state = tp.command(0.05)
    assert (v, state) == (pytest.approx(0.40), "DRIVE") and w == pytest.approx(0.0)


def test_boost_state_and_disable_disarms():
    tp = make()
    tp.on_packet(0.0, 1, True, False, 0, 0)
    tp.on_packet(0.01, 2, True, True, 1000, 0)
    assert tp.command(0.02)[2] == "BOOST"
    tp.on_packet(0.03, 3, False, False, 1000, 0)       # drive switched off
    assert tp.command(0.04) == (0.0, 0.0, "DISARMED")
    tp.on_packet(0.05, 4, True, False, 1000, 0)        # pushed while re-enabling: stays off
    assert tp.command(0.06)[2] == "DISARMED"


def test_link_timeout_stops_and_requires_rearming():
    tp = make()
    tp.on_packet(0.0, 1, True, False, 0, 0)
    tp.on_packet(0.1, 2, True, False, 1000, 0)
    assert tp.command(0.2)[2] == "DRIVE"
    assert tp.command(0.36) == (0.0, 0.0, "LINK LOST")  # 0.26 s after the last packet
    tp.on_packet(0.4, 3, True, False, 1000, 0)          # link is back, stick still pushed
    assert tp.command(0.41)[2] == "DISARMED"


def test_never_heard_from_is_link_lost():
    assert make().command(100.0) == (0.0, 0.0, "LINK LOST")


def test_replayed_and_old_packets_are_rejected():
    tp = make()
    assert tp.on_packet(0.0, 10, True, False, 0, 0) is True
    assert tp.on_packet(0.01, 10, True, False, 1000, 0) is False     # replay
    assert tp.on_packet(0.02, 9, True, False, 1000, 0) is False      # older
    assert tp.command(0.03)[:2] == (0.0, 0.0)
    assert math.isclose(tp.last_rx, 0.0)                              # a replay must not feed the watchdog


def armed_teleop(link_hold_s):
    """A teleop that is armed and driving at t = 10 s."""
    tp = Teleop(Params(link_hold_s=link_hold_s))
    tp.on_packet(10.0, 1, True, False, 0, 0)
    tp.on_packet(10.02, 2, True, False, 600, 0)
    return tp


def test_link_hold_keeps_armed_with_zero_output_and_resumes_at_rest():
    tp = armed_teleop(-1.0)
    assert tp.command(10.1)[2] == "DRIVE"
    assert tp.command(10.5) == (0.0, 0.0, "LINK HOLD")      # silent past the 0.25 s timeout
    assert tp.command(500.0) == (0.0, 0.0, "LINK HOLD")     # no deadline with -1
    tp.on_packet(500.1, 3, True, False, 600, 0)             # link back, stick still deflected
    assert tp.command(500.11) == (0.0, 0.0, "READY")        # armed, but held at zero
    tp.on_packet(500.12, 4, True, False, 0, 0)              # stick at rest again
    tp.on_packet(500.14, 5, True, False, 600, 0)
    assert tp.command(500.15)[2] == "DRIVE"


def test_link_hold_needs_no_rearm_after_return():
    tp = armed_teleop(-1.0)
    tp.command(11.0)
    tp.on_packet(12.0, 3, True, False, 0, 0)
    assert tp.command(12.01)[2] == "READY"                  # still armed, no R1 needed


def test_link_hold_explicit_disable_disarms():
    tp = armed_teleop(-1.0)
    tp.command(11.0)
    tp.on_packet(12.0, 3, False, False, 0, 0)               # user pressed R1 / Options
    assert tp.command(12.01) == (0.0, 0.0, "DISARMED")


def test_link_hold_finite_expires_to_link_lost():
    tp = armed_teleop(5.0)
    assert tp.command(12.0)[2] == "LINK HOLD"
    assert tp.command(20.0) == (0.0, 0.0, "LINK LOST")
    tp.on_packet(21.0, 3, True, False, 0, 0)
    assert tp.command(21.01) == (0.0, 0.0, "READY")
