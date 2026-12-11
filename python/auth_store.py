"""Salted PBKDF2-HMAC-SHA256 password persistence and per-session scope authorization."""

import hashlib
import hmac
import json
import os
import secrets
import tempfile
import threading
import time

PBKDF2_ITERATIONS = 200_000
DEFAULT_PASSWORD = os.environ.get("SPARTAN_DEFAULT_PASSWORD", "spartan123")
PROTECTED_SCOPES = frozenset({"resources", "controls", "wifi", "imu", "waypoint"})


def _atomic_write_bytes(path, payload_bytes):
    parent = os.path.dirname(os.path.abspath(path))
    os.makedirs(parent, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".auth_", suffix=".tmp", dir=parent)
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


def _hash_password(password, salt_hex=None):
    salt = bytes.fromhex(salt_hex) if salt_hex else secrets.token_bytes(16)
    dk = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt, PBKDF2_ITERATIONS)
    return salt.hex(), dk.hex()


class AuthManager:
    """Manages master password hash on disk and authenticated Socket.IO sessions."""

    def __init__(self, path, default_password=DEFAULT_PASSWORD):
        self.path = path
        self.default_password = str(default_password or "spartan123")
        self._lock = threading.Lock()
        self._salt_hex = ""
        self._hash_hex = ""
        self._using_default = True
        self._sessions = {}  # sid -> {"logged_in": bool, "scopes": set[str], "token": str, "ts": float}
        self._tokens = {}    # token -> sid
        self._load_or_init()

    def _load_or_init(self):
        if os.path.isfile(self.path):
            try:
                with open(self.path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                salt = str(data.get("salt", ""))
                h = str(data.get("hash", ""))
                if len(salt) >= 16 and len(h) == 64:
                    self._salt_hex = salt
                    self._hash_hex = h
                    self._using_default = bool(data.get("using_default", False))
                    return
            except Exception:
                pass
        salt, h = _hash_password(self.default_password)
        self._salt_hex = salt
        self._hash_hex = h
        self._using_default = True
        self._save_locked()

    def _save_locked(self):
        payload = json.dumps({
            "version": 1,
            "alg": "pbkdf2_sha256",
            "iterations": PBKDF2_ITERATIONS,
            "salt": self._salt_hex,
            "hash": self._hash_hex,
            "using_default": self._using_default,
            "updated_at": round(time.time(), 3),
        }, indent=2).encode("utf-8")
        _atomic_write_bytes(self.path, payload)

    def verify_password(self, candidate):
        if not isinstance(candidate, str) or not candidate:
            return False
        with self._lock:
            salt_hex = self._salt_hex
            expected_hex = self._hash_hex
        _, got_hex = _hash_password(candidate, salt_hex)
        return hmac.compare_digest(got_hex, expected_hex)

    def is_using_default(self):
        with self._lock:
            return self._using_default

    def login(self, sid, password):
        if not self.verify_password(password):
            return None
        token = secrets.token_urlsafe(24)
        with self._lock:
            old = self._sessions.get(sid)
            if old and old.get("token"):
                self._tokens.pop(old["token"], None)
            self._sessions[sid] = {
                "logged_in": True,
                "scopes": set(),
                "token": token,
                "ts": time.time(),
            }
            self._tokens[token] = sid
            return self._session_payload_locked(sid)

    def resume_session(self, new_sid, token):
        if not isinstance(token, str) or not token:
            return None
        with self._lock:
            old_sid = self._tokens.get(token)
            if not old_sid:
                return None
            old_sess = self._sessions.get(old_sid)
            if not old_sess or not old_sess.get("logged_in"):
                return None
            if old_sid != new_sid:
                self._sessions.pop(old_sid, None)
                old_sess["ts"] = time.time()
                self._sessions[new_sid] = old_sess
                self._tokens[token] = new_sid
            return self._session_payload_locked(new_sid)

    def token_has_scope(self, token, scope):
        scope_norm = str(scope or "").strip().lower()
        with self._lock:
            sid = self._tokens.get(str(token or ""))
            if not sid:
                return False
            sess = self._sessions.get(sid)
            return bool(sess and sess.get("logged_in") and scope_norm in sess.get("scopes", set()))

    def logout(self, sid):
        with self._lock:
            old = self._sessions.pop(sid, None)
            if old and old.get("token"):
                self._tokens.pop(old["token"], None)

    def unlock_scope(self, sid, scope, password):
        scope_norm = str(scope or "").strip().lower()
        if scope_norm not in PROTECTED_SCOPES:
            raise ValueError(f"Unknown scope: {scope!r}")
        if not self.is_logged_in(sid):
            return False, "Not logged in"
        if not self.verify_password(password):
            return False, "Invalid password"
        with self._lock:
            sess = self._sessions.get(sid)
            if not sess or not sess.get("logged_in"):
                return False, "Not logged in"
            sess["scopes"].add(scope_norm)
            return True, self._session_payload_locked(sid)

    def lock_scope(self, sid, scope=None):
        with self._lock:
            sess = self._sessions.get(sid)
            if not sess:
                return None
            if scope is None:
                sess["scopes"].clear()
            else:
                sess["scopes"].discard(str(scope).strip().lower())
            return self._session_payload_locked(sid)

    def change_password(self, sid, current_password, new_password):
        if not self.is_logged_in(sid):
            return False, "Login required"
        if not self.verify_password(current_password):
            return False, "Current password is incorrect"
        if not isinstance(new_password, str) or len(new_password) < 4:
            return False, "New password must be at least 4 characters"
        if len(new_password) > 128:
            return False, "New password too long (max 128 characters)"
        salt, h = _hash_password(new_password)
        with self._lock:
            self._salt_hex = salt
            self._hash_hex = h
            self._using_default = False
            self._save_locked()
            return True, self._session_payload_locked(sid)

    def is_logged_in(self, sid):
        with self._lock:
            sess = self._sessions.get(sid)
            return bool(sess and sess.get("logged_in"))

    def has_scope(self, sid, scope):
        scope_norm = str(scope or "").strip().lower()
        with self._lock:
            sess = self._sessions.get(sid)
            return bool(sess and sess.get("logged_in") and scope_norm in sess.get("scopes", set()))

    def any_session_has_scope(self, scope):
        scope_norm = str(scope or "").strip().lower()
        with self._lock:
            return any(
                sess.get("logged_in") and scope_norm in sess.get("scopes", set())
                for sess in self._sessions.values()
            )

    def _session_payload_locked(self, sid):
        sess = self._sessions.get(sid)
        if not sess or not sess.get("logged_in"):
            return {
                "logged_in": False,
                "unlocked": [],
                "using_default": self._using_default,
            }
        return {
            "logged_in": True,
            "unlocked": sorted(sess["scopes"]),
            "token": sess["token"],
            "using_default": self._using_default,
        }

    def session_status(self, sid):
        with self._lock:
            return self._session_payload_locked(sid)
