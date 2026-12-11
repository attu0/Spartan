import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))

import pytest

from waypoint_nav import (
    bearing_deg,
    compute_waypoint_cmd,
    haversine_m,
    validate_mission_settings,
    validate_waypoints,
    wrap180,
)


def test_haversine_known_distances():
    assert haversine_m(17.0542, 74.2638, 17.0542, 74.2638) == pytest.approx(0.0, abs=1e-6)
    # 1 degree latitude ~ 111.195 km
    d_lat = haversine_m(0.0, 0.0, 1.0, 0.0)
    assert 111000.0 < d_lat < 111400.0


def test_bearing_cardinals():
    assert bearing_deg(17.0, 74.0, 17.01, 74.0) == pytest.approx(0.0, abs=0.2)
    assert bearing_deg(17.0, 74.0, 17.0, 74.01) == pytest.approx(90.0, abs=0.2)
    assert bearing_deg(17.0, 74.0, 16.99, 74.0) == pytest.approx(180.0, abs=0.2)
    assert bearing_deg(17.0, 74.0, 17.0, 73.99) == pytest.approx(270.0, abs=0.2)


def test_wrap180():
    assert wrap180(0) == 0.0
    assert wrap180(179) == 179.0
    assert wrap180(181) == -179.0
    assert wrap180(-181) == 179.0
    assert wrap180(360) == 0.0


def test_validate_waypoints_and_settings():
    wps = validate_waypoints([
        {"lat": 17.0542, "lon": 74.2638, "label": "Start", "pass_through": True},
        {"lat": "17.0545", "lon": "74.2640"},
    ])
    assert len(wps) == 2
    assert wps[0]["pass_through"] is True
    assert wps[1]["label"] == "WP2"
    assert wps[1]["pass_through"] is False

    with pytest.raises(ValueError):
        validate_waypoints([])
    with pytest.raises(ValueError):
        validate_waypoints([{"lat": 95.0, "lon": 0.0}])
    with pytest.raises(ValueError):
        validate_waypoints([{"lat": float("nan"), "lon": 0.0}])

    cfg = validate_mission_settings({"arrivalRadiusM": 100.0, "cruiseSpeed": 0.1, "beepOnReach": False})
    assert cfg["arrivalRadiusM"] == 25.0
    assert cfg["cruiseSpeed"] == 0.2
    assert cfg["beepOnReach"] is False


def test_compute_waypoint_cmd_turns_and_arrival():
    # Target is due East (~90 deg), rover facing North (0 deg) -> turn RIGHT (angular < 0)
    cmd = compute_waypoint_cmd(17.0542, 74.2638, 0.0, 17.0542, 74.2642, {"turnSpeed": 0.6})
    assert cmd["reached"] is False
    assert cmd["action"] == "TURN_RIGHT"
    assert cmd["linear"] == 0.0
    assert cmd["angular"] == pytest.approx(-0.6, abs=1e-6)

    # Target is due North (0 deg), rover facing East (90 deg) -> turn LEFT (angular > 0)
    cmd_l = compute_waypoint_cmd(17.0542, 74.2638, 90.0, 17.0546, 74.2638, {"turnSpeed": 0.5})
    assert cmd_l["action"] == "TURN_LEFT"
    assert cmd_l["linear"] == 0.0
    assert cmd_l["angular"] == pytest.approx(0.5, abs=1e-6)

    # Small error (+12 deg) -> forward drive + slight right steer (angular < 0)
    cmd_s = compute_waypoint_cmd(17.0542, 74.2638, 78.0, 17.0542, 74.2645, {"cruiseSpeed": 0.7})
    assert cmd_s["reached"] is False
    assert cmd_s["linear"] > 0.0
    assert cmd_s["angular"] < 0.0

    # Within arrival radius -> stop
    cmd_done = compute_waypoint_cmd(17.0542, 74.2638, 45.0, 17.054205, 74.263805, {"arrivalRadiusM": 2.5})
    assert cmd_done["reached"] is True
    assert cmd_done["linear"] == 0.0
    assert cmd_done["angular"] == 0.0


def test_closed_loop_convergence():
    lat, lon, hdg = 17.05420, 74.26380, 180.0  # facing South initially
    targets = [(17.05435, 74.26395), (17.05440, 74.26375)]
    dt = 0.1
    for t_lat, t_lon in targets:
        reached = False
        for _ in range(400):
            cmd = compute_waypoint_cmd(lat, lon, hdg, t_lat, t_lon, {"arrivalRadiusM": 2.0})
            if cmd["reached"]:
                reached = True
                break
            # Turning right (angular < 0) increases heading
            hdg = (hdg - cmd["angular"] * 60.0 * dt) % 360.0
            speed_mps = cmd["linear"] * 1.5
            lat += (speed_mps * math.cos(math.radians(hdg)) * dt) / 111320.0
            lon += (speed_mps * math.sin(math.radians(hdg)) * dt) / (
                111320.0 * math.cos(math.radians(lat))
            )
        assert reached, f"Failed to converge to {(t_lat, t_lon)}; ended at {(lat, lon)}"
