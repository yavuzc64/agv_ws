"""Pure calibration formulas (no ROS, no I/O).

Conventions (REP-103): x forward, y left, positive yaw counter-clockwise. Wheel angles are
positive when the wheel rolls forward. Distances passed in are signed: negative when the
vehicle drove backwards. Nothing here applies UMBmark: its sign convention is to be confirmed
together with the field measurements.
"""

import math
import statistics


def wrap_angle(a):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def unwrap_step(prev_unwrapped, new_wrapped):
    """Continue an unwrapped angle with a newly measured wrapped one (shortest step)."""
    return prev_unwrapped + wrap_angle(new_wrapped - prev_unwrapped)


def quaternion_to_yaw(z, w):
    """Yaw of a planar quaternion (only z and w are used, as the driver publishes them)."""
    return 2.0 * math.atan2(z, w)


def rotation_from_turns(full_turns, residual_deg):
    """Magnitude of a physical rotation in rad from counted full turns plus a residual angle."""
    return math.radians(full_turns * 360.0 + residual_deg)


def wheel_radius_from_run(distance_m, wheel_angle_rad):
    """True wheel radius = travelled distance / wheel angle change (both of the same wheel).

    Returns None when the wheel barely turned (the ratio would be meaningless).
    """
    if abs(wheel_angle_rad) < 1e-6:
        return None
    return abs(distance_m) / abs(wheel_angle_rad)


def radius_after_scale(current_radius, measured_distance_m, odom_distance_m):
    """wheel_radius_new = wheel_radius * measured / odom (the API.md calibration rule)."""
    if abs(odom_distance_m) < 1e-9:
        return None
    return current_radius * abs(measured_distance_m) / abs(odom_distance_m)


def heading_from_wheel_distances(d_left, d_right, track_width):
    """Heading change (rad, CCW +) of a differential drive from the two signed wheel distances.

    Valid for small heading changes of a (nearly) straight run; for exact arcs the formula is
    still the exact heading change of the arc model.
    """
    return (d_right - d_left) / track_width


def wheel_distances_from_heading(d_mean, heading_rad, track_width):
    """Invert heading_from_wheel_distances: (d_left, d_right) from the mean distance and heading."""
    half = heading_rad * track_width / 2.0
    return d_mean - half, d_mean + half


def radius_ratio(radius_left, radius_right):
    """right / left wheel radius ratio (None if either is unknown)."""
    if not radius_left or not radius_right:
        return None
    return radius_right / radius_left


def radii_from_heading(d_mean, heading_rad, track_width, angle_left_rad, angle_right_rad):
    """Per-wheel radii from the mean travelled distance and the measured end heading.

    Uses the final heading instead of per-wheel distance measurements (a cross-check of the
    four-point method). Returns (radius_left, radius_right).
    """
    d_left, d_right = wheel_distances_from_heading(d_mean, heading_rad, track_width)
    return (wheel_radius_from_run(d_left, angle_left_rad),
            wheel_radius_from_run(d_right, angle_right_rad))


def odom_rotation_from_wheels(angle_left_rad, angle_right_rad, wheel_radius, track_width):
    """Rotation (rad, CCW +) the driver's odometry reports for the given wheel angle changes."""
    return wheel_radius * (angle_right_rad - angle_left_rad) / track_width


def track_width_from_spin(track_width, odom_rotation_rad, real_rotation_rad):
    """track_new = track * odom_rotation / real_rotation (magnitudes; the API.md rule).

    If the odometry over-reports the rotation, the real (effective) track is wider.
    """
    if abs(real_rotation_rad) < 1e-6:
        return None
    return track_width * abs(odom_rotation_rad) / abs(real_rotation_rad)


def pose_error_in_start_frame(odom_pose, measured_pose):
    """Odometry minus measured final pose, both in the start frame.

    Poses are (x forward, y left, yaw CCW rad) relative to the start pose; the odometry is reset
    at the start, so its pose already is in that frame. Returns a dict with the per-axis error
    (odom - measured), the position error norm and the wrapped heading error. Entries of a
    missing measurement are None.
    """
    ox, oy, oyaw = odom_pose
    mx, my, myaw = measured_pose
    out = {"dx_m": None, "dy_m": None, "dyaw_rad": None, "dist_m": None}
    if mx is not None:
        out["dx_m"] = ox - mx
    if my is not None:
        out["dy_m"] = oy - my
    if myaw is not None:
        out["dyaw_rad"] = wrap_angle(oyaw - myaw)
    if out["dx_m"] is not None and out["dy_m"] is not None:
        out["dist_m"] = math.hypot(out["dx_m"], out["dy_m"])
    return out


def mean_std(values):
    """(mean, sample std, n) of the non-None values; (None, None, 0) when empty."""
    v = [x for x in values if x is not None]
    if not v:
        return None, None, 0
    return statistics.fmean(v), (statistics.stdev(v) if len(v) > 1 else 0.0), len(v)
