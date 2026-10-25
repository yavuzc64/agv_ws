"""Abort conditions of a run (pure logic, no ROS)."""

import math
from dataclasses import dataclass


@dataclass
class Snapshot:
    """Everything the monitor looks at, sampled once per control tick."""

    elapsed: float             # s since the run started
    have_odom: bool
    odom_age: float            # s since the last /odom message
    have_diag: bool
    diag_age: float
    diag_level: int            # DiagnosticStatus level: 0 OK, 1 WARN, 2 ERROR
    diag_message: str
    link: str                  # 'Running', ...
    fault_flags: str           # 'none' or comma separated names
    motor_flags: tuple         # (ch1, ch2) strings, 'none' or comma separated
    dist_from_start: float
    cmd_v: float
    cmd_w: float
    odom_v: float
    odom_w: float
    motor_amps: tuple = (float("nan"), float("nan"))


@dataclass
class SafetyConfig:
    max_distance: float = 4.5      # m from the start pose
    time_limit: float = 120.0      # s for the whole run
    odom_timeout: float = 0.5
    diag_timeout: float = 3.0
    abort_motor_flags: tuple = ("LoopError", "Stall")
    no_motion_time: float = 3.0    # commanded motion with no measured motion for this long


class SafetyMonitor:
    """check() returns an abort reason (str) or None. Stateless except the no-motion timer."""

    def __init__(self, cfg=None):
        self.cfg = cfg or SafetyConfig()
        self._still_since = None

    def check(self, s, tolerant=False):
        c = self.cfg
        if s.elapsed > c.time_limit:
            return f"run time limit {c.time_limit:.0f} s exceeded"
        if s.dist_from_start > c.max_distance:
            return f"{s.dist_from_start:.2f} m from the start (limit {c.max_distance:.2f} m)"
        if not tolerant and (not s.have_odom or s.odom_age > c.odom_timeout):
            return f"no /odom for {s.odom_age:.2f} s (limit {c.odom_timeout} s)"
        if not tolerant:
            if not s.have_diag or s.diag_age > c.diag_timeout:
                return f"no /diagnostics for {s.diag_age:.1f} s (limit {c.diag_timeout} s)"
            if s.link != "Running":
                return f"controller link is '{s.link}', not Running"
        if not tolerant and s.have_diag:
            if s.diag_level >= 2:
                return f"diagnostics ERROR: {s.diag_message}"
            if s.fault_flags not in ("none", ""):
                return f"controller fault flags: {s.fault_flags}"
            for ch, flags in enumerate(s.motor_flags, start=1):
                for name in flags.split(","):
                    if name in c.abort_motor_flags:
                        return f"motor ch{ch} flag {name}"
        if not tolerant and not self._moving_as_commanded(s):
            return (f"commanded (v={s.cmd_v:.2f}, w={s.cmd_w:.2f}) but no motion measured "
                    f"for {c.no_motion_time:.0f} s")
        return None

    def _moving_as_commanded(self, s):
        wants = abs(s.cmd_v) > 0.05 or abs(s.cmd_w) > 0.1
        moves = abs(s.odom_v) > 0.01 or abs(s.odom_w) > 0.02
        if not wants or moves or math.isnan(s.odom_v):
            self._still_since = None
            return True
        if self._still_since is None:
            self._still_since = s.elapsed
        return s.elapsed - self._still_since < self.cfg.no_motion_time
