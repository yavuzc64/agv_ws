"""Odometry-feedback motion segments (pure logic, no ROS).

A segment commands a constant (v, w) and ends on distance, yaw or time. Distance and yaw
segments are stopped by the odometry: the zero command is issued early by the braking margin
v^2/(2*decel) + v*latency, so repeated runs end at the same place. After the zero command the
controller waits (braking phase) until the vehicle is measurably at rest.
"""

import math
from dataclasses import dataclass, field

from .calib_math import unwrap_step

# Above this speed the operator has to pass --allow-fast.
FAST_LINEAR = 0.45


@dataclass
class Limits:
    """What the driver will really do with a command (it clips silently)."""

    max_linear: float = 0.42
    max_angular: float = 1.0
    max_wheel_speed: float = 0.42   # m/s of one wheel, from max_motor_rpm
    wheel_radius: float = 0.10
    track_width: float = 0.535
    gear_ratio: float = 15.0
    linear_decel: float = 1.0
    angular_decel: float = 2.0
    source: str = "defaults"

    @classmethod
    def from_params(cls, p, source="driver"):
        """Build from the driver's parameter dict (names as in API.md); missing ones keep defaults."""
        d = cls()
        for name in ("wheel_radius", "track_width", "gear_ratio", "linear_decel", "angular_decel"):
            if name in p and p[name] is not None:
                setattr(d, name, float(p[name]))
        rpm = float(p.get("max_motor_rpm", 600.0))
        d.max_wheel_speed = rpm / d.gear_ratio * 2.0 * math.pi / 60.0 * d.wheel_radius
        d.max_linear = min(float(p.get("max_linear_vel", 0.5)), d.max_wheel_speed)
        d.max_angular = min(float(p.get("max_angular_vel", 1.0)),
                            d.max_wheel_speed / (d.track_width / 2.0))
        d.source = source
        return d


def check_command(v, w, limits, allow_fast=False):
    """Return an error string when (v, w) must not be run, else None."""
    if abs(v) > FAST_LINEAR and not allow_fast:
        return f"speed {abs(v):.2f} m/s is above {FAST_LINEAR} m/s: pass --allow-fast"
    if abs(v) > limits.max_linear + 1e-9:
        return f"speed {abs(v):.2f} m/s is above the driver limit {limits.max_linear:.3f} m/s"
    if abs(w) > limits.max_angular + 1e-9:
        return f"turn rate {abs(w):.2f} rad/s is above the driver limit {limits.max_angular:.3f} rad/s"
    wheel = abs(v) + abs(w) * limits.track_width / 2.0
    if wheel > limits.max_wheel_speed + 1e-9:
        return (f"wheel speed {wheel:.2f} m/s for (v={v}, w={w}) is above the driver limit "
                f"{limits.max_wheel_speed:.3f} m/s")
    return None


@dataclass
class Segment:
    """One constant-command stretch of a run.

    stop_on: 'distance' (target metres along the start heading), 'yaw' (target |rad|) or
    'time' (duration s). kind 'silent' publishes nothing for `duration` (cmd_vel timeout test).
    action: 'estop' or 'clear_faults' service call made once at the start of the segment.
    tolerant: the safety monitor ignores faults, link loss and missing /odom (distance and time
    limits stay armed): for tests that provoke exactly those.
    """

    name: str
    v: float = 0.0
    w: float = 0.0
    stop_on: str = "time"
    target: float = 0.0
    duration: float = 0.0
    silent: bool = False
    action: str = None
    tolerant: bool = False        # faults, link loss and a silent /odom are expected here
    brake: bool = True            # wait for standstill after the segment
    max_time: float = None        # abort limit for the segment (default derived)

    def time_limit(self):
        if self.max_time is not None:
            return self.max_time
        if self.stop_on == "distance" and abs(self.v) > 1e-6:
            return self.target / abs(self.v) * 2.0 + 10.0
        if self.stop_on == "yaw" and abs(self.w) > 1e-6:
            return self.target / abs(self.w) * 2.0 + 10.0
        return self.duration + 10.0


@dataclass
class Pose:
    x: float
    y: float
    yaw: float   # unwrapped


@dataclass
class Command:
    v: float
    w: float
    publish: bool = True
    done: bool = False


@dataclass
class SegmentController:
    seg: Segment
    linear_decel: float = 1.0
    angular_decel: float = 2.0
    latency: float = 0.1
    settle_time: float = 0.6
    max_brake_time: float = 6.0
    phase: str = field(default="new", init=False)
    _t0: float = field(default=0.0, init=False)
    _start: Pose = field(default=None, init=False)
    _t_brake: float = field(default=0.0, init=False)
    _t_rest: float = field(default=None, init=False)
    progress: float = field(default=0.0, init=False)

    def start(self, pose, t):
        self._start = Pose(pose.x, pose.y, pose.yaw)
        self._t0 = t
        self.phase = "move"

    def margin(self):
        s = self.seg
        if s.stop_on == "distance":
            return s.v * s.v / (2.0 * self.linear_decel) + abs(s.v) * self.latency
        if s.stop_on == "yaw":
            return s.w * s.w / (2.0 * self.angular_decel) + abs(s.w) * self.latency
        return 0.0

    def _progress(self, pose, t):
        s = self.seg
        if s.stop_on == "distance":
            hx, hy = math.cos(self._start.yaw), math.sin(self._start.yaw)
            along = (pose.x - self._start.x) * hx + (pose.y - self._start.y) * hy
            return along if s.v >= 0 else -along
        if s.stop_on == "yaw":
            dyaw = pose.yaw - self._start.yaw
            return dyaw if s.w >= 0 else -dyaw
        return t - self._t0

    def update(self, pose, odom_v, odom_w, t):
        """Advance one control tick; returns the Command to publish."""
        s = self.seg
        if self.phase == "new":
            self.start(pose, t)
        self.progress = self._progress(pose, t)

        if self.phase == "move":
            if s.silent:
                if t - self._t0 >= s.duration:
                    return self._finish(t)
                return Command(0.0, 0.0, publish=False)
            if s.stop_on == "time":
                reached = (t - self._t0) >= s.duration
            else:
                reached = self.progress + self.margin() >= s.target
            if not reached:
                return Command(s.v, s.w)
            if not s.brake:
                return self._finish(t)
            self.phase = "brake"
            self._t_brake = t
            self._t_rest = None

        if self.phase == "brake":
            at_rest = abs(odom_v) < 0.01 and abs(odom_w) < 0.02
            if at_rest and self._t_rest is None:
                self._t_rest = t
            elif not at_rest:
                self._t_rest = None
            settled = self._t_rest is not None and t - self._t_rest >= self.settle_time
            if settled or t - self._t_brake >= self.max_brake_time:
                return self._finish(t)
            return Command(0.0, 0.0)
        return Command(0.0, 0.0, done=True)

    def _finish(self, t):
        self.phase = "done"
        return Command(0.0, 0.0, done=True)


def unwrap_pose(prev, x, y, yaw_wrapped):
    """Pose with the yaw continued from the previous unwrapped pose (None at the first sample)."""
    if prev is None:
        return Pose(x, y, yaw_wrapped)
    return Pose(x, y, unwrap_step(prev.yaw, yaw_wrapped))
