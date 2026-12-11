"""Rover-side persistent route storage backed by an atomically written JSON file."""

import json
import os
import tempfile
import threading
import time

from waypoint_nav import validate_mission_settings, validate_waypoints

MAX_ROUTES = 50
MAX_STORE_BYTES = 262144  # 256 KB cap


def _sanitize_name(raw_name):
    name = str(raw_name if raw_name is not None else "").strip()
    name = " ".join(name.split())
    if not name:
        raise ValueError("Route name cannot be empty")
    if len(name) > 64:
        name = name[:64].strip()
    return name


def _atomic_write_bytes(path, payload_bytes):
    parent = os.path.dirname(os.path.abspath(path))
    os.makedirs(parent, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".routes_", suffix=".tmp", dir=parent)
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(payload_bytes)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_path, path)
    except Exception:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise


class RouteStore:
    """Thread-safe route persistence on the UNO Q (`routes.json`)."""

    def __init__(self, path, max_routes=MAX_ROUTES, max_bytes=MAX_STORE_BYTES):
        self.path = path
        self.max_routes = int(max_routes)
        self.max_bytes = int(max_bytes)
        self._lock = threading.Lock()
        self._routes = {}
        self._load_from_disk()

    def _load_from_disk(self):
        if not os.path.isfile(self.path):
            self._routes = {}
            return
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                data = json.load(f)
            raw_routes = data.get("routes", []) if isinstance(data, dict) else []
            loaded = {}
            for item in raw_routes:
                if not isinstance(item, dict):
                    continue
                try:
                    name = _sanitize_name(item.get("name"))
                    wps = validate_waypoints(item.get("waypoints"))
                    settings = validate_mission_settings(item.get("settings"))
                    updated_at = float(item.get("updated_at") or time.time())
                except Exception:
                    continue
                loaded[name] = {
                    "name": name,
                    "updated_at": updated_at,
                    "waypoints": wps,
                    "settings": settings,
                }
            self._routes = loaded
        except Exception:
            self._routes = {}

    def _flush_locked(self):
        ordered = sorted(
            self._routes.values(),
            key=lambda r: float(r.get("updated_at", 0.0)),
            reverse=True,
        )
        encoded = json.dumps({"version": 1, "routes": ordered}, indent=2).encode("utf-8")
        if len(encoded) > self.max_bytes:
            raise ValueError(f"Route store exceeds size cap ({len(encoded)} > {self.max_bytes} bytes)")
        _atomic_write_bytes(self.path, encoded)

    def list_routes(self):
        with self._lock:
            ordered = sorted(
                self._routes.values(),
                key=lambda r: float(r.get("updated_at", 0.0)),
                reverse=True,
            )
            return [json.loads(json.dumps(r)) for r in ordered]

    def get_route(self, name):
        clean_name = _sanitize_name(name)
        with self._lock:
            route = self._routes.get(clean_name)
            return json.loads(json.dumps(route)) if route is not None else None

    def save_route(self, name, waypoints, settings=None):
        clean_name = _sanitize_name(name)
        clean_wps = validate_waypoints(waypoints)
        clean_settings = validate_mission_settings(settings)
        entry = {
            "name": clean_name,
            "updated_at": round(time.time(), 3),
            "waypoints": clean_wps,
            "settings": clean_settings,
        }
        with self._lock:
            if clean_name not in self._routes and len(self._routes) >= self.max_routes:
                raise ValueError(f"Route limit reached (max {self.max_routes} routes)")
            prev = self._routes.get(clean_name)
            self._routes[clean_name] = entry
            try:
                self._flush_locked()
            except Exception:
                if prev is None:
                    self._routes.pop(clean_name, None)
                else:
                    self._routes[clean_name] = prev
                raise
            return json.loads(json.dumps(entry))

    def delete_route(self, name):
        clean_name = _sanitize_name(name)
        with self._lock:
            prev = self._routes.pop(clean_name, None)
            if prev is None:
                return False
            try:
                self._flush_locked()
            except Exception:
                self._routes[clean_name] = prev
                raise
            return True
