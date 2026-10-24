"""Pure joystick-packet logic, no ROS and no I/O: arming, link timeout, stick shaping and mixing.

Behaviour is the one of the old robot_alici.py, expressed in physical units:
stick (-1..1) -> square curve -> turn softening while moving fast -> left/right mix ->
scale (normal or boost) -> wheel speeds (m/s) -> body twist (v, w).
"""
import math
from dataclasses import dataclass


@dataclass
class Params:
    normal_speed: float = 0.40      # m/s per wheel at full stick (old: 200/1000 of MXRPM, gear 15)
    boost_factor: float = 2.0       # full stick with the boost flag set
    hard_limit: float = 0.80        # m/s per wheel, absolute cap (old HARD_LIMIT 400/1000)
    turn_factor: float = 0.5        # how much turning is softened at full throttle
    arm_threshold: int = 50         # |throttle| and |turn| must be below this to arm
    timeout: float = 0.25           # s without a valid packet -> stop at once
    track_width: float = 0.50       # m; only used to turn wheel speeds into (v, w)

    def validate(self):
        if not 0 < self.normal_speed * self.boost_factor <= self.hard_limit or \
                self.normal_speed <= 0 or self.timeout <= 0 or self.track_width <= 0 or \
                not 0.0 <= self.turn_factor <= 1.0:
            raise ValueError("inconsistent speed parameters")


def clamp(v, lo, hi):
    if v != v:          # NaN -> 0
        return 0.0
    return max(lo, min(hi, v))


def shape(x):
    """Square curve: small stick movements are fine, full stick is full speed. Sign kept."""
    x = clamp(x, -1.0, 1.0)
    return math.copysign(x * x, x)


def wheel_speeds(throttle, turn, boost, p):
    """Stick values (-1000..1000) to (left, right) wheel speeds in m/s.

    Positive turn is a turn to the right (clockwise): the left wheel is faster.
    """
    t = shape(throttle / 1000.0)
    u = shape(turn / 1000.0)
    u *= 1.0 - (1.0 - p.turn_factor) * abs(t)
    left = clamp(t + u, -1.0, 1.0)
    right = clamp(t - u, -1.0, 1.0)
    scale = min(p.normal_speed * (p.boost_factor if boost else 1.0), p.hard_limit)
    return left * scale, right * scale


def to_twist(v_left, v_right, track_width):
    """(v, w): w is positive counter-clockwise (REP-103), so a right turn gives w < 0."""
    return (v_left + v_right) / 2.0, (v_right - v_left) / track_width


class Teleop:
    """Packet state machine. Time is passed in (monotonic seconds) so it is testable."""

    def __init__(self, params=None):
        self.p = params or Params()
        self.p.validate()
        self.armed = False
        self.last_seq = -1
        self.last_rx = None
        self._throttle = 0
        self._turn = 0
        self._boost = False

    def on_packet(self, now, seq, enable, boost, throttle, turn):
        """Feed one authenticated packet. Returns False if it was a stale or replayed one."""
        if seq <= self.last_seq:
            return False
        self.last_seq = seq
        self.last_rx = now
        if not enable:
            self.armed = False
            self._throttle = self._turn = 0
            self._boost = False
        elif not self.armed:
            # Commands are ignored until the stick has been seen at rest.
            self._throttle = self._turn = 0
            self._boost = False
            if abs(throttle) < self.p.arm_threshold and abs(turn) < self.p.arm_threshold:
                self.armed = True
        else:
            self._throttle, self._turn, self._boost = throttle, turn, boost
        return True

    def command(self, now):
        """(v, w, state). Anything but an armed, live link is an immediate zero."""
        link_ok = self.last_rx is not None and (now - self.last_rx) < self.p.timeout
        if not link_ok:
            self.armed = False
            self._throttle = self._turn = 0
            self._boost = False
            return 0.0, 0.0, "LINK LOST"
        if not self.armed:
            return 0.0, 0.0, "DISARMED"
        vl, vr = wheel_speeds(self._throttle, self._turn, self._boost, self.p)
        v, w = to_twist(vl, vr, self.p.track_width)
        if self._throttle or self._turn:
            state = "BOOST" if self._boost else "DRIVE"
        else:
            state = "READY"
        return v, w, state
