"""The ground test scenarios T1..T8 as lists of runs (pure logic, no ROS).

Every function returns a list of RunSpec; the CLI executes them one after another with an
operator prompt in between. Codes match docs/GROUND_TESTS.md.
"""

import math
from dataclasses import dataclass, field

from .motion import Segment

TAU = 2.0 * math.pi


@dataclass
class RunSpec:
    test: str                  # 'T3'
    label: str                 # shown to the operator
    segments: list
    measure: str = "none"      # key of the physical-measurement form (prompts.FORMS)
    meta: dict = field(default_factory=dict)
    extent: float = 0.0        # expected furthest distance from the start (m), for the pre-check


def _alternate(n, first, second):
    """first, second, first, second ... n of each."""
    out = []
    for _ in range(n):
        out += [first, second]
    return out


def _dirs(which, n, first, second):
    if which == "both":
        return _alternate(n, first, second)
    return [which] * n


def t1(duration=60.0):
    seg = Segment("stationary", duration=duration, brake=False)
    return [RunSpec("T1", f"stationary {duration:.0f} s", [seg], "none",
                    {"duration_s": duration})]


def t2(speeds=(0.10, 0.20, 0.30, 0.40), repeat=2, hold=6.0):
    runs = []
    for v in speeds:
        for i in range(repeat):
            sign = 1 if i % 2 == 0 else -1
            seg = Segment(f"hold {sign * v:+.2f} m/s", v=sign * v, stop_on="time", duration=hold)
            runs.append(RunSpec("T2", f"speed step {sign * v:+.2f} m/s for {hold:.0f} s", [seg],
                                "none", {"speed": sign * v, "hold_s": hold},
                                extent=v * hold + v * v / 2.0 + 0.2))
    return runs


def _line_runs(test, speeds, distance, repeat, which):
    runs = []
    for v in speeds:
        for d in _dirs(which, repeat, "forward", "backward"):
            sign = 1 if d == "forward" else -1
            seg = Segment(f"{d} {distance:.2f} m", v=sign * v, stop_on="distance", target=distance)
            runs.append(RunSpec(test, f"{d} {distance:.2f} m at {v:.2f} m/s", [seg], "straight",
                                {"direction": d, "speed": v, "distance_m": distance},
                                extent=distance + 0.15))
    return runs


def t3(distance=4.0, speed=0.20, repeat=3, which="both"):
    return _line_runs("T3", [speed], distance, repeat, which)


def t4(rotations=2.0, rate=0.5, repeat=3, which="both"):
    runs = []
    for d in _dirs(which, repeat, "ccw", "cw"):
        sign = 1 if d == "ccw" else -1
        seg = Segment(f"spin {d}", w=sign * rate, stop_on="yaw", target=rotations * TAU)
        runs.append(RunSpec("T4", f"spin in place {d.upper()}, {rotations:g} turns at {rate:g} rad/s",
                            [seg], "spin", {"direction": d, "rate": rate, "rotations": rotations},
                            extent=0.3))
    return runs


def t5(side=3.0, laps=1, speed=0.20, rate=0.5, repeat=5, which="both"):
    runs = []
    for d in _dirs(which, repeat, "ccw", "cw"):
        sign = 1 if d == "ccw" else -1
        segs = []
        for lap in range(laps):
            for corner in range(4):
                segs.append(Segment(f"lap{lap + 1} side{corner + 1}", v=speed,
                                    stop_on="distance", target=side))
                segs.append(Segment(f"lap{lap + 1} corner{corner + 1}", w=sign * rate,
                                    stop_on="yaw", target=math.pi / 2.0))
        runs.append(RunSpec("T5", f"{side:g} m square {d.upper()}, {laps} lap(s)", segs, "square",
                            {"direction": d, "side_m": side, "laps": laps, "speed": speed,
                             "rate": rate},
                            extent=side * math.sqrt(2.0) + 0.1))
    return runs


def t6(speeds=(0.10, 0.30, 0.40), distance=4.0, repeat=2):
    return _line_runs("T6", list(speeds), distance, repeat, "both")


def t7(speed=0.20, rate=0.30, turns=2.0, repeat=1, which="both"):
    runs = []
    for d in _dirs(which, repeat, "ccw", "cw"):
        sign = 1 if d == "ccw" else -1
        seg = Segment(f"circle {d}", v=speed, w=sign * rate, stop_on="yaw", target=turns * TAU)
        radius = speed / rate
        runs.append(RunSpec("T7", f"circle R={radius:.2f} m {d.upper()}, {turns:g} turns", [seg],
                            "circle", {"direction": d, "speed": speed, "rate": rate,
                                       "turns": turns, "radius_m": radius},
                            extent=2.0 * radius + 0.2))
    return runs


def t8(case="cut", speeds=(0.20, 0.40), repeat=1, drive_time=3.0, wait=3.0):
    runs = []
    for v in speeds:
        for _ in range(repeat):
            drive = Segment(f"drive {v:.2f} m/s", v=v, stop_on="time", duration=drive_time,
                            brake=False)
            extent = v * drive_time + 0.5
            if case == "cut":
                segs = [drive, Segment("cmd_vel cut", silent=True, duration=wait, brake=False)]
                label = f"command cut at {v:.2f} m/s"
            elif case == "estop":
                segs = [drive,
                        Segment("emergency_stop service", silent=True, action="estop",
                                duration=wait, tolerant=True, brake=False),
                        Segment("clear_faults service", silent=True, action="clear_faults",
                                duration=wait, tolerant=True, brake=False)]
                label = f"emergency_stop service at {v:.2f} m/s"
            elif case == "manual":
                # The operator provokes the event (hardware e-stop button, Ctrl+C on the driver,
                # cable pull); the runner only drives, logs and keeps the distance/time limits.
                segs = [Segment(f"drive {v:.2f} m/s, provoke the event", v=v, stop_on="time",
                                duration=drive_time * 3.0, tolerant=True, brake=False)]
                label = f"manual event at {v:.2f} m/s"
                extent = v * drive_time * 3.0 + 0.5
            else:
                raise ValueError(f"unknown T8 case {case!r}")
            runs.append(RunSpec("T8", label, segs, "stop",
                                {"case": case, "speed": v}, extent=extent))
    return runs


def estimate_duration(spec):
    """Rough run time in seconds (ramps and braking included generously)."""
    total = 3.0
    for seg in spec.segments:
        if seg.stop_on == "distance" and abs(seg.v) > 1e-6:
            total += seg.target / abs(seg.v) + 3.0
        elif seg.stop_on == "yaw" and abs(seg.w) > 1e-6:
            total += seg.target / abs(seg.w) + 3.0
        else:
            total += seg.duration + (3.0 if seg.brake else 0.0)
    return total
