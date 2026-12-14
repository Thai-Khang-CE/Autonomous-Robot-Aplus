import json
from pathlib import Path
import subprocess
from types import SimpleNamespace

import pytest

from robot_aplus_rl import independent_abort
from independent_gazebo_abort import run as run_abort, run_scheduled, ESTOP_SERVICE


def test_atomic_heartbeat_replaces_previous_complete_record(tmp_path):
    path = tmp_path / "heartbeat.json"
    independent_abort.write_json_atomic(path, {"sequence": 1})
    independent_abort.write_json_atomic(path, {"sequence": 2})
    assert json.loads(path.read_text()) == {"sequence": 2}
    assert list(tmp_path.glob("*.tmp")) == []


def test_explicit_abort_trigger_uses_estop_and_persists_events(tmp_path, monkeypatch):
    heartbeat = tmp_path / "heartbeat.json"
    trigger = tmp_path / "trigger.json"
    log = tmp_path / "events.jsonl"
    trigger.write_text(json.dumps({"event_id": "episode-stop-1"}))
    calls = []

    def fake_run(command, **kwargs):
        calls.append(command)
        return subprocess.CompletedProcess(command, 0, "data: true\n", "")

    monkeypatch.setattr("independent_gazebo_abort.subprocess.run", fake_run)
    assert run_abort(heartbeat, trigger, log, lease_s=0.1, wall_timeout_s=1.0) == 0
    rows = [json.loads(line) for line in log.read_text().splitlines()]
    assert [row["event"] for row in rows] == [
        "monitor_started", "abort_triggered", "abort_service_result"
    ]
    assert rows[-1]["success"] is True
    assert calls[0][calls[0].index("-s") + 1] == ESTOP_SERVICE


def test_bad_explicit_trigger_fails_closed(tmp_path, monkeypatch):
    heartbeat = tmp_path / "heartbeat.json"
    trigger = tmp_path / "trigger.json"
    log = tmp_path / "events.jsonl"
    trigger.write_text("{}")
    monkeypatch.setattr(
        "independent_gazebo_abort.subprocess.run",
        lambda command, **kwargs: subprocess.CompletedProcess(command, 0, "data: true", ""),
    )
    assert run_abort(heartbeat, trigger, log, lease_s=0.1, wall_timeout_s=1.0) == 0
    rows = [json.loads(line) for line in log.read_text().splitlines()]
    assert rows[1]["reason"] == "malformed_explicit_trigger"
def test_missing_initial_heartbeat_triggers_after_startup_grace(tmp_path, monkeypatch):
    heartbeat = tmp_path / "heartbeat.json"
    trigger = tmp_path / "trigger.json"
    log = tmp_path / "events.jsonl"
    calls = []
    def fake_run(command, **kwargs):
        calls.append(command)
        return subprocess.CompletedProcess(command, 0, "data: true", "")
    monkeypatch.setattr("independent_gazebo_abort.subprocess.run", fake_run)
    assert run_abort(heartbeat, trigger, log, lease_s=0.05, wall_timeout_s=1.0,
                     startup_grace_s=0.05) == 0
    rows = [json.loads(line) for line in log.read_text().splitlines()]
    assert rows[1]["reason"] == "heartbeat_missing"
    assert calls


def test_ready_handshake_is_written_before_heartbeat_is_required(tmp_path, monkeypatch):
    heartbeat = tmp_path / "heartbeat.json"
    trigger = tmp_path / "trigger.json"
    ready = tmp_path / "ready.json"
    log = tmp_path / "events.jsonl"
    trigger.write_text(json.dumps({"event_id": "handshake-test"}))
    monkeypatch.setattr(
        "independent_gazebo_abort.subprocess.run",
        lambda command, **kwargs: subprocess.CompletedProcess(command, 0, "data: true", ""),
    )
    assert run_abort(heartbeat, trigger, log, lease_s=0.1, wall_timeout_s=1.0,
                     ready_path=ready) == 0
    assert json.loads(ready.read_text())["event"] == "monitor_ready"


def test_heartbeat_never_renews_an_expired_lease(tmp_path, monkeypatch):
    path = tmp_path / "heartbeat.json"
    times = iter((100, 102, 350))
    monkeypatch.setattr(independent_abort, "monotonic_ns", lambda: next(times))
    started = independent_abort.refresh_heartbeat(path, {"sequence": 1}, None, lease_ns=250)
    with pytest.raises(RuntimeError, match="before refresh"):
        independent_abort.refresh_heartbeat(path, {"sequence": 2}, started, lease_ns=250)
    assert json.loads(path.read_text()) == {"sequence": 1, "monotonic_ns": 100}


def test_heartbeat_delayed_write_fails_closed(tmp_path, monkeypatch):
    path = tmp_path / "heartbeat.json"
    times = iter((200, 350))
    monkeypatch.setattr(independent_abort, "monotonic_ns", lambda: next(times))
    with pytest.raises(RuntimeError, match="during refresh"):
        independent_abort.refresh_heartbeat(path, {"sequence": 2}, 100, lease_ns=250)


def test_abort_uses_clock_sample_after_heartbeat_read(tmp_path, monkeypatch):
    heartbeat = tmp_path / "heartbeat.json"
    trigger = tmp_path / "trigger.json"
    log = tmp_path / "events.jsonl"
    boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    now = 100_000_000
    trigger_reads = 0

    def read_object(path):
        nonlocal now, trigger_reads
        if path == trigger:
            trigger_reads += 1
            return {"event_id": "explicit-after-healthy-read"} if trigger_reads > 1 else None
        assert path == heartbeat
        now += 10_000_000
        return {"boot_id": boot_id, "monotonic_ns": now - 1_000_000}

    monkeypatch.setattr("independent_gazebo_abort._read_object", read_object)
    monkeypatch.setattr("independent_gazebo_abort.time.monotonic_ns", lambda: now)
    monkeypatch.setattr("independent_gazebo_abort.time.sleep", lambda _: None)
    monkeypatch.setattr(
        "independent_gazebo_abort.subprocess.run",
        lambda command, **kwargs: subprocess.CompletedProcess(command, 0, "data: true", ""),
    )
    assert run_abort(heartbeat, trigger, log, lease_s=0.25, wall_timeout_s=1.0) == 0
    rows = [json.loads(line) for line in log.read_text().splitlines()]
    assert rows[1]["reason"] == "explicit_trigger"
    assert rows[1]["event_id"] == "explicit-after-healthy-read"


def test_native_abort_reports_success_and_uses_prepared_client(tmp_path, monkeypatch):
    calls = []

    def request(value):
        calls.append(value)
        return True, SimpleNamespace(data=True)

    monkeypatch.setattr("independent_gazebo_abort._native_stop_client", lambda probe_log: request)
    trigger = tmp_path / "trigger.json"
    trigger.write_text(json.dumps({"event_id": "native-stop"}))
    ready = tmp_path / "ready.json"
    log = tmp_path / "events.jsonl"
    assert run_abort(tmp_path / "heartbeat.json", trigger, log, lease_s=0.25,
                     wall_timeout_s=2.0, ready_path=ready, native_gazebo=True) == 0
    assert calls == [True]
    assert json.loads(ready.read_text())["transport"] == "gazebo_native"
    result = json.loads(log.read_text().splitlines()[-1])
    assert result["success"]
    assert result["transport"] == "gazebo_native"


@pytest.mark.parametrize("changes", [
    {"boot_id": "previous-boot"}, {"clock": "ROS_TIME"}, {"deadline_ns": 100},
    {"deadline_ns": 4_000_000_101}, {"deadline_ns": True}, {"deadline_ns": float("inf")},
    {"event_id": ""},
])
def test_scheduled_stop_rejects_stale_or_invalid_clock(changes):
    value = {"clock": "CLOCK_MONOTONIC", "boot_id": "current", "deadline_ns": 1000,
             "event_id": "bounded-test", **changes}
    with pytest.raises(ValueError, match="invalid independent stop schedule"):
        independent_abort.validate_stop_schedule(value, boot_id="current", now_ns=100)


@pytest.mark.parametrize("valid_schedule", [True, False])
def test_prepared_stop_is_single_use_and_invalid_schedule_still_stops(tmp_path, monkeypatch,
                                                                   valid_schedule):
    import independent_gazebo_abort as guard
    schedule = tmp_path / "schedule.json"
    ready = tmp_path / "ready.json"
    log = tmp_path / "trace.jsonl"
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    calls = []
    now = 100_000_000

    def request(value):
        calls.append(value)
        return True, SimpleNamespace(data=value)

    def read_schedule(path):
        assert path == schedule
        assert json.loads(ready.read_text())["warmup_success"]
        assert calls == [False], "no stop before explicit schedule or fail-closed rejection"
        return {"clock": "CLOCK_MONOTONIC", "boot_id": boot if valid_schedule else "old",
                "deadline_ns": 105_000_000, "event_id": "single-stop"}

    def advance(seconds):
        nonlocal now
        now += round(seconds * 1e9)

    monkeypatch.setattr(guard, "_native_stop_client", lambda _: request)
    monkeypatch.setattr(guard, "_read_object", read_schedule)
    monkeypatch.setattr(guard.time, "monotonic_ns", lambda: now)
    monkeypatch.setattr(guard.time, "sleep", advance)
    assert run_scheduled(schedule, ready, log) == (0 if valid_schedule else 1)
    assert calls == [False, True]  # One warmup, one stop, never an arm or retry.
    rows = [json.loads(line) for line in log.read_text().splitlines()]
    result = rows[-1]
    assert result["event"] == "stop_request_return" and result["success"]
    assert result["boot_id"] == boot and result["clock"] == "CLOCK_MONOTONIC"
    assert result["requested_ns"] == result["completed_ns"]
    assert any(row["event"] == ("schedule_accepted" if valid_schedule else "schedule_rejected")
               for row in rows)


def test_failed_native_warmup_cannot_establish_ready(tmp_path, monkeypatch):
    import independent_gazebo_abort as guard
    calls = []
    def request(value):
        calls.append(value)
        return False, None
    monkeypatch.setattr(guard, "_native_stop_client", lambda _: request)
    ready = tmp_path / "ready.json"
    assert run_scheduled(tmp_path / "schedule.json", ready, tmp_path / "trace.jsonl") == 1
    assert not ready.exists() and calls == [False]
