import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))

import pytest

from route_store import RouteStore


def test_route_store_save_load_delete(tmp_path):
    store_path = tmp_path / "routes.json"
    store = RouteStore(str(store_path))

    saved = store.save_route(
        "Field Loop A",
        [
            {"lat": 17.0542, "lon": 74.2638, "label": "Start", "pass_through": False},
            {"lat": 17.0545, "lon": 74.2641, "label": "Turn", "pass_through": True},
        ],
        {"arrivalRadiusM": 3.0, "cruiseSpeed": 0.7, "turnSpeed": 0.55, "beepOnReach": False},
    )
    assert saved["name"] == "Field Loop A"
    assert len(saved["waypoints"]) == 2
    assert saved["waypoints"][1]["pass_through"] is True
    assert saved["settings"]["arrivalRadiusM"] == 3.0

    # Reload from disk into a fresh RouteStore instance
    reloaded = RouteStore(str(store_path))
    listed = reloaded.list_routes()
    assert len(listed) == 1
    assert listed[0]["name"] == "Field Loop A"

    loaded = reloaded.get_route("Field Loop A")
    assert loaded is not None
    assert loaded["waypoints"][0]["lat"] == pytest.approx(17.0542)

    # No leftover temp files
    assert [p.name for p in tmp_path.iterdir()] == ["routes.json"]

    assert reloaded.delete_route("Field Loop A") is True
    assert reloaded.delete_route("Field Loop A") is False
    assert reloaded.list_routes() == []


def test_route_store_validation_and_caps(tmp_path):
    store_path = tmp_path / "routes.json"
    store = RouteStore(str(store_path), max_routes=2, max_bytes=1024)

    with pytest.raises(ValueError):
        store.save_route("   ", [{"lat": 17.0, "lon": 74.0}])
    with pytest.raises(ValueError):
        store.save_route("Bad", [])

    store.save_route("R1", [{"lat": 17.0, "lon": 74.0}])
    store.save_route("R2", [{"lat": 17.1, "lon": 74.1}])

    with pytest.raises(ValueError, match="limit"):
        store.save_route("R3", [{"lat": 17.2, "lon": 74.2}])

    # Existing valid file stays intact after failed save
    data = json.loads(store_path.read_text(encoding="utf-8"))
    assert len(data["routes"]) == 2
