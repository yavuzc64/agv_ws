"""Calibration suggestions from one run's summary and the physical measurements (pure logic).

Only formulas that are settled are used (see calib_math). The suggestions are *per run*; the
`summary` command averages repeats. Nothing here writes to the driver parameters.
"""

import math

from . import calib_math as cm


def _deg(rad):
    return None if rad is None else math.degrees(rad)


def _pct(a, b):
    """(a - b) / b in percent, None when undefined."""
    if a is None or b is None or abs(b) < 1e-12:
        return None
    return (a - b) / b * 100.0


def _all(*vals):
    return all(v is not None for v in vals)


def suggest_straight(meta, summary, phys, params):
    """T3/T6: per-wheel radii, scale, heading cross-check, pose error."""
    out = {}
    dl_ang = summary.get("wheel_angle_left_rad")
    dr_ang = summary.get("wheel_angle_right_rad")
    r_cur = params["wheel_radius"]
    track = params["track_width"]
    sign = -1.0 if meta.get("direction") == "backward" else 1.0
    if not _all(dl_ang, dr_ang):
        return {"note": "no wheel angle data in the run"}
    odom_dist = r_cur * (dl_ang + dr_ang) / 2.0
    out["odom_distance_m"] = odom_dist
    d_left, d_right = phys.get("d_left"), phys.get("d_right")
    if _all(d_left, d_right):
        r_left = cm.wheel_radius_from_run(d_left, dl_ang)
        r_right = cm.wheel_radius_from_run(d_right, dr_ang)
        d_mean = (d_left + d_right) / 2.0
        out.update({
            "measured_distance_m": sign * d_mean,
            "wheel_radius_left_m": r_left,
            "wheel_radius_right_m": r_right,
            "radius_ratio_right_over_left": cm.radius_ratio(r_left, r_right),
            "wheel_radius_mean_m": (r_left + r_right) / 2.0 if _all(r_left, r_right) else None,
            "wheel_radius_scaled_m": cm.radius_after_scale(r_cur, d_mean, odom_dist),
            "distance_error_pct": _pct(abs(odom_dist), d_mean),
            "heading_from_distances_deg": _deg(
                cm.heading_from_wheel_distances(sign * d_left, sign * d_right, track)),
        })
        if out["wheel_radius_left_m"] and out["wheel_radius_right_m"]:
            diff = abs(r_left - r_right) / out["wheel_radius_mean_m"] * 100.0
            out["left_right_difference_pct"] = diff
    heading = phys.get("heading_deg")
    if heading is not None:
        out["heading_measured_deg"] = heading
        out["heading_odom_deg"] = _deg(summary["final_pose"]["yaw_rad"])
        if d_left is not None and d_right is not None:
            d_mean = sign * (d_left + d_right) / 2.0
            rl, rr = cm.radii_from_heading(d_mean, math.radians(heading), track, dl_ang, dr_ang)
            out["wheel_radius_left_from_heading_m"] = rl
            out["wheel_radius_right_from_heading_m"] = rr
    fp = summary["final_pose"]
    measured_x = sign * (d_left + d_right) / 2.0 if _all(d_left, d_right) else None
    out["pose_error"] = cm.pose_error_in_start_frame(
        (fp["x"], fp["y"], fp["yaw_rad"]),
        (measured_x, phys.get("lateral_m"),
         None if heading is None else math.radians(heading)))
    return out


def suggest_spin(meta, summary, phys, params):
    """T4: effective track width from the odometry rotation versus the real one."""
    out = {}
    fp = summary["final_pose"]
    odom_rot = abs(fp["yaw_unwrapped_rad"])
    out["odom_rotation_deg"] = math.degrees(odom_rot)
    dl_ang = summary.get("wheel_angle_left_rad")
    dr_ang = summary.get("wheel_angle_right_rad")
    if _all(dl_ang, dr_ang):
        out["wheel_based_rotation_deg"] = math.degrees(abs(cm.odom_rotation_from_wheels(
            dl_ang, dr_ang, params["wheel_radius"], params["track_width"])))
    turns, resid = phys.get("full_turns"), phys.get("residual_deg")
    if turns is None and resid is None:
        return out
    real = cm.rotation_from_turns(turns or 0, resid or 0.0)
    out["real_rotation_deg"] = math.degrees(real)
    out["rotation_error_pct"] = _pct(odom_rot, real)
    out["track_width_suggested_m"] = cm.track_width_from_spin(params["track_width"], odom_rot, real)
    if phys.get("center_shift_m") is not None:
        out["center_shift_m"] = phys["center_shift_m"]
    return out


def suggest_closure(meta, summary, phys, params):
    """T5/T7: end pose error in the start frame. UMBmark is deliberately not computed."""
    fp = summary["final_pose"]
    heading = phys.get("heading_deg")
    measured = (phys.get("x_m"), phys.get("y_m"), None if heading is None else math.radians(heading))
    out = {"pose_error": cm.pose_error_in_start_frame((fp["x"], fp["y"], fp["yaw_rad"]), measured),
           "odom_closure_m": math.hypot(fp["x"], fp["y"])}
    if _all(measured[0], measured[1]):
        out["measured_closure_m"] = math.hypot(measured[0], measured[1])
    if phys.get("diameter_m") is not None and meta.get("radius_m"):
        out["diameter_error_pct"] = _pct(phys["diameter_m"], 2.0 * meta["radius_m"])
    if meta.get("laps") is not None:
        out["umbmark"] = "not computed: formula and sign convention to be confirmed with the data"
    return out


def check_stationary(summary):
    """T1: the odometry must not move while the vehicle stands (< 1 mm, < 0.1 deg)."""
    m = summary["max_abs"]
    ok_pose = m["x"] < 1e-3 and m["y"] < 1e-3 and math.degrees(m["yaw"]) < 0.1
    clean = not summary["motor_flags_seen"] and not summary["fault_flags_seen"]
    counters = all((summary.get(k) or 0) == 0 for k in
                   ("bad_lines_delta", "nacks_delta", "odom_glitches_delta"))
    return {
        "drift_x_mm": m["x"] * 1000.0, "drift_y_mm": m["y"] * 1000.0,
        "drift_yaw_deg": math.degrees(m["yaw"]),
        "count_rate_hz_min": summary.get("count_rate_hz_min"),
        "pass_pose": ok_pose, "pass_flags": clean, "pass_counters": counters,
        "pass": bool(ok_pose and clean and counters),
    }


def check_speed_tracking(meta, summary, params):
    """T2: steady odometry speed and motor RPM against the command."""
    seg = next((s for s in summary.get("segments", []) if s.get("steady")), None)
    if seg is None:
        return {"note": "no steady part (run too short)"}
    st = seg["steady"]
    v = meta["speed"]
    expected_rpm = abs(v) / params["wheel_radius"] * params["gear_ratio"] * 60.0 / (2.0 * math.pi)
    return {
        "command_mps": v, "odom_v_mean_mps": st["odom_v_mean"], "odom_v_std_mps": st["odom_v_std"],
        "speed_error_pct": _pct(st["odom_v_mean"], v),
        "expected_motor_rpm": expected_rpm,
        "rpm_ch1_mean": st["rpm_ch1_mean"], "rpm_ch2_mean": st["rpm_ch2_mean"],
        "rpm_ch1_error_pct": _pct(abs(st["rpm_ch1_mean"]) if st["rpm_ch1_mean"] is not None else None,
                                  expected_rpm),
        "rpm_ch2_error_pct": _pct(abs(st["rpm_ch2_mean"]) if st["rpm_ch2_mean"] is not None else None,
                                  expected_rpm),
        "amps_ch1_mean": st["amps_ch1_mean"], "amps_ch2_mean": st["amps_ch2_mean"],
        "motor_flags_seen": summary.get("motor_flags_seen"),
    }


def suggest(measure, meta, summary, phys, params):
    """Dispatch on the test code / form name; returns a dict (possibly empty)."""
    if not summary.get("final_pose"):
        return {}
    if meta.get("test") == "T1":
        return check_stationary(summary)
    if meta.get("test") == "T2":
        return check_speed_tracking(meta, summary, params)
    if measure == "straight":
        return suggest_straight(meta, summary, phys, params)
    if measure == "spin":
        return suggest_spin(meta, summary, phys, params)
    if measure in ("square", "circle"):
        return suggest_closure(meta, summary, phys, params)
    return {}
