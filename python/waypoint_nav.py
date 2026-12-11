"""Hardware-independent geodesic calculations and differential-drive waypoint steering."""

import math

EARTH_RADIUS_M = 6371000.0
MAX_WAYPOINTS = 50


def clamp(val, lo, hi):
    """Clamp numeric `val` into [lo, hi]."""
    return max(lo, min(hi, float(val)))


def wrap360(deg):
    """Normalize an angle in degrees to [0, 360)."""
    return float(deg) % 360.0


def wrap180(deg):
    """Normalize a signed angle difference in degrees to [-180, 180)."""
    return ((float(deg) + 180.0) % 360.0) - 180.0


def haversine_m(lat1, lon1, lat2, lon2):
    """Return great-circle distance in meters between two WGS84 coordinates."""
    p1 = math.radians(float(lat1))
    p2 = math.radians(float(lat2))
    dp = math.radians(float(lat2) - float(lat1))
    dl = math.radians(float(lon2) - float(lon1))
    a = math.sin(dp * 0.5) ** 2 + math.cos(p1) * math.cos(p2) * (math.sin(dl * 0.5) ** 2)
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))
    return EARTH_RADIUS_M * c


def bearing_deg(lat1, lon1, lat2, lon2):
    """Return clockwise forward azimuth [0, 360) from True North (0=N, 90=E)."""
    p1 = math.radians(float(lat1))
    p2 = math.radians(float(lat2))
    dl = math.radians(float(lon2) - float(lon1))
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return wrap360(math.degrees(math.atan2(y, x)))


def _finite_float(val, lo, hi, field_name):
    try:
        num = float(val)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Invalid {field_name}: {val!r}") from exc
    if not math.isfinite(num) or num < lo or num > hi:
        raise ValueError(f"{field_name} out of range [{lo}, {hi}]: {num}")
    return round(num, 7)


def validate_waypoints(raw_list, max_points=MAX_WAYPOINTS):
    """Validate and normalize a list of waypoint dicts."""
    if not isinstance(raw_list, list):
        raise ValueError("waypoints must be a list")
    if len(raw_list) == 0:
        raise ValueError("waypoints list cannot be empty")
    if len(raw_list) > max_points:
        raise ValueError(f"too many waypoints (max {max_points})")

    cleaned = []
    for idx, item in enumerate(raw_list):
        if not isinstance(item, dict):
            raise ValueError(f"waypoint #{idx + 1} must be an object")
        lat = _finite_float(item.get("lat"), -90.0, 90.0, "lat")
        lon = _finite_float(item.get("lon"), -180.0, 180.0, "lon")
        raw_lbl = item.get("label", f"WP{idx + 1}")
        label = str(raw_lbl if raw_lbl is not None else f"WP{idx + 1}").strip()[:40]
        if not label:
            label = f"WP{idx + 1}"
        cleaned.append({
            "lat": lat,
            "lon": lon,
            "label": label,
            "pass_through": bool(item.get("pass_through", False)),
        })
    return cleaned


def _safe_num(val, lo, hi, default):
    try:
        num = float(val)
        if not math.isfinite(num):
            return default
    except (TypeError, ValueError):
        return default
    return round(clamp(num, lo, hi), 3)


def validate_mission_settings(raw_settings=None):
    """Validate and clamp waypoint mission parameters."""
    src = raw_settings if isinstance(raw_settings, dict) else {}
    return {
        "arrivalRadiusM": _safe_num(src.get("arrivalRadiusM"), 0.5, 25.0, 2.5),
        "cruiseSpeed": _safe_num(src.get("cruiseSpeed"), 0.2, 1.0, 0.60),
        "turnSpeed": _safe_num(src.get("turnSpeed"), 0.2, 1.0, 0.60),
        "beepOnReach": bool(src.get("beepOnReach", True)),
    }


def compute_waypoint_cmd(cur_lat, cur_lon, cur_heading_deg, target_lat, target_lon, opts=None):
    """Compute differential-drive (linear, angular) command toward target waypoint.

    Heading convention:
      - cur_heading_deg in [0, 360) clockwise from North (0=N, 90=E, 180=S, 270=W).
      - In main.py wheel_pwms(linear, angular):
          linear > 0 -> forward
          angular > 0 -> turn LEFT (heading decreases)
          angular < 0 -> turn RIGHT (heading increases)
    """
    cfg = validate_mission_settings(opts)
    arrival_radius_m = cfg["arrivalRadiusM"]
    cruise_speed = cfg["cruiseSpeed"]
    turn_speed = cfg["turnSpeed"]

    src_opts = opts if isinstance(opts, dict) else {}
    turn_only_deg = _safe_num(src_opts.get("turnOnlyDeg"), 15.0, 90.0, 35.0)
    steer_kp_deg = _safe_num(src_opts.get("steerKpDeg"), 10.0, 90.0, 35.0)
    max_steer = _safe_num(src_opts.get("maxSteer"), 0.2, 1.0, 0.75)

    dist_m = haversine_m(cur_lat, cur_lon, target_lat, target_lon)
    target_bearing = bearing_deg(cur_lat, cur_lon, target_lat, target_lon)
    heading_deg = wrap360(cur_heading_deg)
    heading_error = wrap180(target_bearing - heading_deg)

    if dist_m <= arrival_radius_m:
        return {
            "reached": True,
            "linear": 0.0,
            "angular": 0.0,
            "action": "ARRIVED",
            "dist_m": round(dist_m, 2),
            "target_bearing": round(target_bearing, 1),
            "heading_deg": round(heading_deg, 1),
            "heading_error": round(heading_error, 1),
        }

    if abs(heading_error) > turn_only_deg:
        # Positive error means target is clockwise (right) -> negative angular turns right.
        angular = -turn_speed if heading_error > 0.0 else turn_speed
        return {
            "reached": False,
            "linear": 0.0,
            "angular": round(angular, 3),
            "action": "TURN_RIGHT" if heading_error > 0.0 else "TURN_LEFT",
            "dist_m": round(dist_m, 2),
            "target_bearing": round(target_bearing, 1),
            "heading_deg": round(heading_deg, 1),
            "heading_error": round(heading_error, 1),
        }

    # Drive forward with proportional steering; slow slightly during turns or near target.
    steer = clamp(-heading_error / steer_kp_deg, -max_steer, max_steer)
    turn_factor = 1.0 - 0.35 * min(1.0, abs(heading_error) / turn_only_deg)
    dist_factor = 0.75 if dist_m < max(arrival_radius_m * 2.0, 4.0) else 1.0
    linear = round(clamp(cruise_speed * turn_factor * dist_factor, 0.15, 1.0), 3)
    angular = round(steer, 3)

    if abs(heading_error) <= 5.0:
        action = "DRIVE"
    elif heading_error > 0.0:
        action = "STEER_RIGHT"
    else:
        action = "STEER_LEFT"

    return {
        "reached": False,
        "linear": linear,
        "angular": angular,
        "action": action,
        "dist_m": round(dist_m, 2),
        "target_bearing": round(target_bearing, 1),
        "heading_deg": round(heading_deg, 1),
        "heading_error": round(heading_error, 1),
    }
