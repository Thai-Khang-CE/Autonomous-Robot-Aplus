import os

import pytest

from robot_aplus_rl import diagnostic_ptrace


_PID = "ROBOT_APLUS_DIAGNOSTIC_PTRACER_PID"
_START = "ROBOT_APLUS_DIAGNOSTIC_PTRACER_START_TICKS"
_BOOT = "ROBOT_APLUS_DIAGNOSTIC_PTRACER_BOOT_ID"


def _valid_environment(monkeypatch):
    pid = os.getpid() + 1000
    monkeypatch.setattr(diagnostic_ptrace, "_boot_id", lambda: "boot-a")
    monkeypatch.setattr(diagnostic_ptrace, "_start_ticks", lambda observed_pid: "98765")
    monkeypatch.setattr(diagnostic_ptrace, "_uids", lambda observed_pid: (os.getuid(),) * 4)
    monkeypatch.setattr(diagnostic_ptrace, "_set_ptracer", lambda observed_pid: None)
    return {_PID: str(pid), _START: "98765", _BOOT: "boot-a"}, pid


def test_optional_ptracer_is_disabled_without_environment():
    assert diagnostic_ptrace.authorize_optional_ptracer({}) is None


def test_optional_ptracer_requires_complete_environment(monkeypatch):
    with pytest.raises(RuntimeError, match="require PID"):
        diagnostic_ptrace.authorize_optional_ptracer({_PID: "1234"})


@pytest.mark.parametrize("pid", ["zero", "0", "1", "-4"])
def test_optional_ptracer_rejects_invalid_pid(monkeypatch, pid):
    env, _ = _valid_environment(monkeypatch)
    env[_PID] = pid
    with pytest.raises(ValueError):
        diagnostic_ptrace.authorize_optional_ptracer(env)


def test_optional_ptracer_rejects_self_pid(monkeypatch):
    env, _ = _valid_environment(monkeypatch)
    env[_PID] = str(os.getpid())
    with pytest.raises(ValueError, match="separate"):
        diagnostic_ptrace.authorize_optional_ptracer(env)


def test_optional_ptracer_requires_current_boot(monkeypatch):
    env, _ = _valid_environment(monkeypatch)
    env[_BOOT] = "previous-boot"
    with pytest.raises(PermissionError, match="boot ID"):
        diagnostic_ptrace.authorize_optional_ptracer(env)


def test_optional_ptracer_requires_same_process_start_time(monkeypatch):
    env, _ = _valid_environment(monkeypatch)
    env[_START] = "1"
    with pytest.raises(PermissionError, match="start time"):
        diagnostic_ptrace.authorize_optional_ptracer(env)


def test_optional_ptracer_requires_same_uid(monkeypatch):
    env, _ = _valid_environment(monkeypatch)
    monkeypatch.setattr(diagnostic_ptrace, "_uids", lambda pid: (os.getuid(), 99999, 99999, 99999))
    with pytest.raises(PermissionError, match="UID"):
        diagnostic_ptrace.authorize_optional_ptracer(env)


def test_optional_ptracer_sets_only_the_exact_validated_pid(monkeypatch):
    env, pid = _valid_environment(monkeypatch)
    seen = []
    monkeypatch.setattr(diagnostic_ptrace, "_set_ptracer", seen.append)
    result = diagnostic_ptrace.authorize_optional_ptracer(env)
    assert seen == [pid]
    assert result == {
        "ptracer_pid": pid,
        "ptracer_start_ticks": "98765",
        "ptracer_boot_id": "boot-a",
        "ptracer_uid": os.getuid(),
        "ptrace_scope_changed": False,
        "ptracer_any_used": False,
    }


def test_optional_ptracer_does_not_hide_prctl_failure(monkeypatch):
    env, _ = _valid_environment(monkeypatch)

    def fail(_pid):
        raise OSError("prctl denied")

    monkeypatch.setattr(diagnostic_ptrace, "_set_ptracer", fail)
    with pytest.raises(OSError, match="prctl denied"):
        diagnostic_ptrace.authorize_optional_ptracer(env)