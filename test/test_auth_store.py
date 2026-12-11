import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))

import pytest

from auth_store import PROTECTED_SCOPES, AuthManager


def test_auth_login_unlock_lock_and_resume(tmp_path):
    auth_path = tmp_path / "auth.json"
    mgr = AuthManager(str(auth_path), default_password="spartan123")

    assert auth_path.is_file()
    data = json.loads(auth_path.read_text(encoding="utf-8"))
    assert "spartan123" not in json.dumps(data)
    assert data["using_default"] is True

    # Invalid login rejected
    assert mgr.login("sid1", "wrong") is None
    assert mgr.is_logged_in("sid1") is False

    # Valid login creates session with all scopes initially locked
    sess = mgr.login("sid1", "spartan123")
    assert sess is not None
    assert sess["logged_in"] is True
    assert sess["unlocked"] == []
    assert sess["using_default"] is True
    token = sess["token"]

    for scope in PROTECTED_SCOPES:
        assert mgr.has_scope("sid1", scope) is False

    # Unlocking requires correct password
    ok, err = mgr.unlock_scope("sid1", "waypoint", "wrong")
    assert ok is False
    assert "Invalid" in err
    assert mgr.has_scope("sid1", "waypoint") is False

    ok, res = mgr.unlock_scope("sid1", "waypoint", "spartan123")
    assert ok is True
    assert mgr.has_scope("sid1", "waypoint") is True
    assert mgr.has_scope("sid1", "controls") is False
    assert mgr.token_has_scope(token, "waypoint") is True

    # Reconnecting with new sid via token preserves auth state
    resumed = mgr.resume_session("sid2", token)
    assert resumed is not None
    assert mgr.is_logged_in("sid1") is False
    assert mgr.is_logged_in("sid2") is True
    assert mgr.has_scope("sid2", "waypoint") is True

    # Lock individual scope or logout
    mgr.lock_scope("sid2", "waypoint")
    assert mgr.has_scope("sid2", "waypoint") is False
    mgr.logout("sid2")
    assert mgr.is_logged_in("sid2") is False
    assert mgr.resume_session("sid3", token) is None


def test_auth_change_password_persists(tmp_path):
    auth_path = tmp_path / "auth.json"
    mgr = AuthManager(str(auth_path), default_password="spartan123")

    # Unauthenticated change rejected
    ok, _ = mgr.change_password("sid1", "spartan123", "newpass99")
    assert ok is False

    mgr.login("sid1", "spartan123")
    ok, _ = mgr.change_password("sid1", "wrong", "newpass99")
    assert ok is False
    ok, _ = mgr.change_password("sid1", "spartan123", "123")
    assert ok is False

    ok, res = mgr.change_password("sid1", "spartan123", "newpass99")
    assert ok is True
    assert res["using_default"] is False

    # Reload from disk into new AuthManager instance
    mgr2 = AuthManager(str(auth_path), default_password="spartan123")
    assert mgr2.is_using_default() is False
    assert mgr2.login("sid9", "spartan123") is None
    assert mgr2.login("sid9", "newpass99") is not None
    assert [p.name for p in tmp_path.iterdir()] == ["auth.json"]
