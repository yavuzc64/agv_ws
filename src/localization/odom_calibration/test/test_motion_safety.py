import math

import pytest

from odom_calibration.motion import (Command, Limits, Pose, Segment, SegmentController,
                                     check_command)
from odom_calibration.safety import SafetyConfig, SafetyMonitor, Snapshot


def simulate(seg, accel=0.5, decel=1.0, ang_accel=1.0, ang_decel=2.0, dt=0.05, latency_steps=2,
             max_t=200.0):
    """Drive a SegmentController against a ramped point vehicle; returns (pose, t, controller)."""
    ctl = SegmentController(seg, linear_decel=decel, angular_decel=ang_decel)
    x = y = yaw = v = w = 0.0
    pending = [Command(0.0, 0.0)] * latency_steps
    t = 0.0
    while t < max_t:
        cmd = ctl.update(Pose(x, y, yaw), v, w, t)
        pending.append(cmd)
        c = pending.pop(0)
        tv = c.v if c.publish else 0.0
        tw = c.w if c.publish else 0.0
        step_v = (accel if abs(tv) > abs(v) else decel) * dt
        step_w = (ang_accel if abs(tw) > abs(w) else ang_decel) * dt
        v += max(-step_v, min(step_v, tv - v))
        w += max(-step_w, min(step_w, tw - w))
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
        t += dt
        if cmd.done:
            return Pose(x, y, yaw), t, ctl
    raise AssertionError("segment never finished")


@pytest.mark.parametrize("v", [0.1, 0.2, 0.4, -0.2])
def test_distance_segment_stops_on_target(v):
    pose, _, _ = simulate(Segment("d", v=v, stop_on="distance", target=2.0))
    assert abs(pose.x) == pytest.approx(2.0, abs=0.03)
    assert (pose.x > 0) == (v > 0)


@pytest.mark.parametrize("w", [0.5, -0.5, 1.0])
def test_yaw_segment_stops_on_target(w):
    pose, _, _ = simulate(Segment("r", w=w, stop_on="yaw", target=2 * math.pi))
    assert abs(pose.yaw) == pytest.approx(2 * math.pi, abs=0.05)
    assert (pose.yaw > 0) == (w > 0)


def test_arc_segment_closes_circle():
    pose, _, _ = simulate(Segment("c", v=0.2, w=0.3, stop_on="yaw", target=2 * math.pi))
    assert abs(pose.yaw) == pytest.approx(2 * math.pi, abs=0.06)
    assert math.hypot(pose.x, pose.y) < 0.15


def test_repeated_runs_identical():
    a, _, _ = simulate(Segment("d", v=0.3, stop_on="distance", target=1.5))
    b, _, _ = simulate(Segment("d", v=0.3, stop_on="distance", target=1.5))
    assert a.x == b.x


def test_time_segment_and_silent():
    _, t, _ = simulate(Segment("t", v=0.2, stop_on="time", duration=3.0))
    assert 3.0 <= t < 3.0 + 6.0
    ctl = SegmentController(Segment("s", silent=True, duration=1.0))
    first = ctl.update(Pose(0, 0, 0), 0, 0, 0.0)
    assert first.publish is False and not first.done
    assert ctl.update(Pose(0, 0, 0), 0, 0, 1.1).done


def test_brake_waits_for_rest_and_gives_up():
    seg = Segment("d", v=0.2, stop_on="distance", target=0.0)
    ctl = SegmentController(seg, max_brake_time=1.0)
    ctl.update(Pose(0, 0, 0), 0.2, 0.0, 0.0)           # reaches the target at once, starts braking
    assert not ctl.update(Pose(0, 0, 0), 0.2, 0.0, 0.5).done   # still moving
    assert ctl.update(Pose(0, 0, 0), 0.2, 0.0, 1.2).done       # brake timeout


def test_limits_from_params():
    lim = Limits.from_params({"wheel_radius": 0.1, "gear_ratio": 15.0, "max_motor_rpm": 600.0,
                              "max_linear_vel": 0.5, "max_angular_vel": 1.0, "track_width": 0.535})
    assert lim.max_wheel_speed == pytest.approx(0.4189, abs=1e-3)
    assert lim.max_linear == pytest.approx(0.4189, abs=1e-3)
    assert lim.max_angular == pytest.approx(1.0)


def test_check_command():
    lim = Limits()
    assert check_command(0.2, 0.0, lim) is None
    assert "allow-fast" in check_command(0.5, 0.0, lim)
    assert "driver limit" in check_command(0.5, 0.0, lim, allow_fast=True)
    assert "turn rate" in check_command(0.0, 1.5, lim)
    assert "wheel speed" in check_command(0.40, 0.8, lim)


def snap(**kw):
    base = dict(elapsed=1.0, have_odom=True, odom_age=0.02, have_diag=True, diag_age=0.2,
                diag_level=0, diag_message="OK", link="Running", fault_flags="none",
                motor_flags=("none", "none"), dist_from_start=1.0, cmd_v=0.2, cmd_w=0.0,
                odom_v=0.2, odom_w=0.0)
    base.update(kw)
    return Snapshot(**base)


@pytest.mark.parametrize("kw,needle", [
    (dict(odom_age=0.6), "/odom"),
    (dict(have_odom=False, odom_age=float("inf")), "/odom"),
    (dict(dist_from_start=4.6), "from the start"),
    (dict(elapsed=121.0), "time limit"),
    (dict(diag_level=2, diag_message="boom"), "ERROR"),
    (dict(fault_flags="EStop"), "fault flags"),
    (dict(motor_flags=("none", "LoopError,AmpLimit")), "LoopError"),
    (dict(motor_flags=("Stall", "none")), "Stall"),
    (dict(link="Connecting"), "Connecting"),
    (dict(diag_age=4.0), "/diagnostics"),
])
def test_safety_aborts(kw, needle):
    reason = SafetyMonitor().check(snap(**kw))
    assert reason is not None and needle in reason


def test_safety_ok_and_amp_limit_is_not_an_abort():
    assert SafetyMonitor().check(snap()) is None
    assert SafetyMonitor().check(snap(motor_flags=("AmpLimit", "none"), diag_level=1)) is None


def test_safety_tolerant_ignores_faults_but_not_distance():
    mon = SafetyMonitor()
    assert mon.check(snap(fault_flags="EStop", diag_level=2, link="Disconnected",
                          odom_age=5.0), tolerant=True) is None
    assert "from the start" in mon.check(snap(dist_from_start=9.0), tolerant=True)


def test_safety_no_motion_timer():
    mon = SafetyMonitor(SafetyConfig(no_motion_time=3.0))
    assert mon.check(snap(elapsed=1.0, odom_v=0.0)) is None
    assert mon.check(snap(elapsed=3.5, odom_v=0.0)) is None
    assert "no motion" in mon.check(snap(elapsed=4.5, odom_v=0.0))
    mon2 = SafetyMonitor()
    mon2.check(snap(elapsed=1.0, odom_v=0.0))
    assert mon2.check(snap(elapsed=2.0, odom_v=0.2)) is None      # moving resets the timer
    assert mon2.check(snap(elapsed=4.5, odom_v=0.0)) is None
