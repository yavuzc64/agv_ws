"""Plain-text overview of results.jsonl (offline; operator-facing text is Turkish)."""

import math

from . import calib_math as cm


def _g(d, *keys):
    for k in keys:
        if not isinstance(d, dict):
            return None
        d = d.get(k)
    return d


def _fmt(v, spec=".4f", unit=""):
    return "-" if v is None else f"{v:{spec}}{unit}"


def _agg(values, spec=".4f", unit=""):
    m, s, n = cm.mean_std(values)
    if n == 0:
        return "-"
    return f"{m:{spec}}{unit} ± {s:{spec}}{unit} (n={n})"


def format_records(records):
    """Return the text of the summary table for a list of result records."""
    out = []
    by_test = {}
    for r in records:
        by_test.setdefault(r.get("test"), []).append(r)
    for test in sorted(k for k in by_test if k):
        rows = by_test[test]
        out.append(f"== {test}: {len(rows)} koşu")
        if test in ("T3", "T6"):
            out += _straight(rows)
        elif test == "T4":
            out += _spin(rows)
        elif test in ("T5", "T7"):
            out += _closure(rows)
        elif test == "T1":
            for r in rows:
                s = r.get("suggestion") or {}
                out.append(f"  {r['name']}: kayma x={_fmt(s.get('drift_x_mm'), '.2f')} mm "
                           f"y={_fmt(s.get('drift_y_mm'), '.2f')} mm yaw={_fmt(s.get('drift_yaw_deg'), '.3f')}° "
                           f"-> {'GEÇTİ' if s.get('pass') else 'KALDI'}")
        elif test == "T2":
            for r in rows:
                s = r.get("suggestion") or {}
                out.append(f"  {r['name']}: komut {_fmt(s.get('command_mps'), '+.2f')} m/s, odom "
                           f"{_fmt(s.get('odom_v_mean_mps'), '.3f')} m/s "
                           f"(hata {_fmt(s.get('speed_error_pct'), '.2f', ' %')}), "
                           f"RPM hata ch1 {_fmt(s.get('rpm_ch1_error_pct'), '.1f', ' %')} "
                           f"ch2 {_fmt(s.get('rpm_ch2_error_pct'), '.1f', ' %')}, "
                           f"bayrak {s.get('motor_flags_seen') or '-'}")
        elif test == "T8":
            for r in rows:
                seg = next((s for s in (_g(r, "summary", "segments") or [])
                            if "odom_stop_distance_m" in s), {})
                ph = r.get("physical") or {}
                out.append(f"  {r['name']} ({_g(r, 'meta', 'case')}, {_g(r, 'meta', 'speed')} m/s): odom durma "
                           f"{_fmt(seg.get('odom_stop_distance_m'), '.3f', ' m')} / "
                           f"{_fmt(seg.get('odom_stop_time_s'), '.2f', ' s')}; ölçülen "
                           f"{_fmt(ph.get('stop_distance_cm'), '.0f', ' cm')}, sarsıntı {ph.get('jolt') or '-'}")
        out.append("")
    return "\n".join(out)


def _group(rows, key_fn):
    g = {}
    for r in rows:
        g.setdefault(key_fn(r), []).append(r)
    return g


def _straight(rows):
    out = []
    for r in rows:
        s = r.get("suggestion") or {}
        out.append(f"  {r['name']} {_g(r, 'meta', 'direction')} {_g(r, 'meta', 'speed')} m/s: "
                   f"r_sol={_fmt(s.get('wheel_radius_left_m'), '.5f')} r_sağ={_fmt(s.get('wheel_radius_right_m'), '.5f')} "
                   f"mesafe hata {_fmt(s.get('distance_error_pct'), '+.2f', ' %')} "
                   f"yön(ölç/odom) {_fmt(s.get('heading_measured_deg'), '.2f')}/{_fmt(s.get('heading_odom_deg'), '.2f')}°")
    for speed, grp in sorted(_group(rows, lambda r: _g(r, "meta", "speed")).items(),
                             key=lambda kv: (kv[0] is None, kv[0])):
        sugg = [r.get("suggestion") or {} for r in grp]
        out.append(f"  -- hız {speed} m/s, {len(grp)} koşu:")
        out.append(f"     r_sol   : {_agg([s.get('wheel_radius_left_m') for s in sugg], '.5f', ' m')}")
        out.append(f"     r_sağ   : {_agg([s.get('wheel_radius_right_m') for s in sugg], '.5f', ' m')}")
        out.append(f"     r_ortak : {_agg([s.get('wheel_radius_mean_m') for s in sugg], '.5f', ' m')}")
        out.append(f"     sağ/sol : {_agg([s.get('radius_ratio_right_over_left') for s in sugg], '.4f')}")
    out.append("  Not: yeni wheel_radius önerisini yaml'a işlemeden önce birlikte teyit edelim.")
    return out


def _spin(rows):
    out = []
    for r in rows:
        s = r.get("suggestion") or {}
        out.append(f"  {r['name']} {_g(r, 'meta', 'direction')}: odom {_fmt(s.get('odom_rotation_deg'), '.1f')}° "
                   f"gerçek {_fmt(s.get('real_rotation_deg'), '.1f')}° "
                   f"track önerisi {_fmt(s.get('track_width_suggested_m'), '.4f', ' m')}")
    for d, grp in sorted(_group(rows, lambda r: _g(r, "meta", "direction")).items(),
                         key=lambda kv: str(kv[0])):
        sugg = [r.get("suggestion") or {} for r in grp]
        out.append(f"  -- {d}: track {_agg([s.get('track_width_suggested_m') for s in sugg], '.4f', ' m')}")
    sugg_all = [(r.get("suggestion") or {}).get("track_width_suggested_m") for r in rows]
    out.append(f"  -- tümü: track {_agg(sugg_all, '.4f', ' m')}")
    out.append("  Not: önce T3'ten wheel_radius'u işleyip sürücüyü yeniden başlat, T4'ü ondan sonra yap.")
    return out


def _closure(rows):
    out = []
    for r in rows:
        e = (r.get("suggestion") or {}).get("pose_error") or {}
        out.append(f"  {r['name']} {_g(r, 'meta', 'direction')}: odom-ölçülen dx={_fmt(e.get('dx_m'), '+.3f')} "
                   f"dy={_fmt(e.get('dy_m'), '+.3f')} m, |e|={_fmt(e.get('dist_m'), '.3f')} m, "
                   f"dyaw={_fmt(None if e.get('dyaw_rad') is None else math.degrees(e['dyaw_rad']), '+.2f')}°")
    out.append("  Not: UMBmark formülü bilerek hesaplanmadı; ham hatalar yukarıda.")
    return out
