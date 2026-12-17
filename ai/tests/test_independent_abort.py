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


@pytest.mark.parametrize("request_raises", [False, True])
def test_abort_dispatch_precedes_durable_trigger_log(tmp_path, monkeypatch, request_raises):
    import independent_gazebo_abort as guard

    trigger = tmp_path / "trigger.json"
    trigger.write_text(json.dumps({"event_id": "stop-before-log"}))
    log = tmp_path / "events.jsonl"
    observations = []
    original_append = guard._append_event

    def request(value):
        observations.append("request")
        assert value is True
        assert "abort_triggered" not in log.read_text()
        if request_raises:
            raise OSError("transport failed")
        return True, SimpleNamespace(data=True)

    def append(path, event, **fields):
        observations.append(event)
        original_append(path, event, **fields)

    monkeypatch.setattr(guard, "_native_stop_client", lambda _: request)
    monkeypatch.setattr(guard, "_append_event", append)
    status = guard.run(tmp_path / "heartbeat.json", trigger, log, lease_s=0.25,
                       wall_timeout_s=2.0, native_gazebo=True)
    completion = "abort_service_error" if request_raises else "abort_service_result"
    assert status == int(request_raises)
    assert observations == ["monitor_started", "request", "abort_triggered", completion]
    records = [json.loads(line) for line in log.read_text().splitlines()]
    assert records[-2]["monotonic_ns"] <= records[-1]["monotonic_ns"]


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


def test_validated_progress_checkpoints_keep_the_original_heartbeat_lease(tmp_path, monkeypatch):
    # A long publish/validation segment and the following segment have distinct
    # completed progress points. Each renewal still must fit the same 250ms lease.
    clock = iter((1_100_000_000, 1_138_000_000, 1_216_000_000, 1_254_000_000))
    written = []
    monkeypatch.setattr(independent_abort, "monotonic_ns", lambda: next(clock))
    monkeypatch.setattr(independent_abort, "write_json_atomic",
                        lambda path, fields, durable: written.append((fields, durable)))
    previous = independent_abort.refresh_heartbeat(
        tmp_path / "heartbeat.json", {"sequence": 1}, 1_000_000_000, lease_ns=250_000_000
    )
    previous = independent_abort.refresh_heartbeat(
        tmp_path / "heartbeat.json", {"sequence": 2}, previous, lease_ns=250_000_000
    )
    assert previous == 1_216_000_000
    assert [fields["monotonic_ns"] for fields, _ in written] == [1_100_000_000, 1_216_000_000]
    assert all(durable is False for _, durable in written)


def test_combined_work_without_progress_checkpoint_still_expires(tmp_path, monkeypatch):
    clock = iter((1_216_000_000, 1_254_000_000))
    monkeypatch.setattr(independent_abort, "monotonic_ns", lambda: next(clock))
    monkeypatch.setattr(independent_abort, "write_json_atomic", lambda *args, **kwargs: None)
    with pytest.raises(RuntimeError, match="lease interrupted during refresh"):
        independent_abort.refresh_heartbeat(
            tmp_path / "heartbeat.json", {}, 1_000_000_000, lease_ns=250_000_000
        )


def test_late_progress_checkpoint_cannot_recover_an_expired_heartbeat(tmp_path, monkeypatch):
    writes = []
    monkeypatch.setattr(independent_abort, "monotonic_ns", lambda: 1_250_000_000)
    monkeypatch.setattr(independent_abort, "write_json_atomic",
                        lambda *args, **kwargs: writes.append(args))
    with pytest.raises(RuntimeError, match="lease interrupted before refresh"):
        independent_abort.refresh_heartbeat(
            tmp_path / "heartbeat.json", {}, 1_000_000_000, lease_ns=250_000_000
        )
    assert writes == []


@pytest.mark.skipif(not Path("/dev/shm").is_dir(), reason="Linux tmpfs runtime fixture")
def test_live_heartbeat_uses_private_tmpfs_and_cleans_up_only_its_directory():
    import os
    import stat
    directory = independent_abort.create_live_heartbeat_directory()
    root = Path(directory.name)
    try:
        assert root.parent == Path("/dev/shm").resolve()
        assert stat.S_IMODE(root.stat().st_mode) == 0o700
        assert root.stat().st_uid == os.getuid()
        path = root / "heartbeat.json"
        independent_abort.refresh_heartbeat(path, {"sequence": 1}, None, lease_ns=250_000_000)
        assert json.loads(path.read_text())["sequence"] == 1
    finally:
        directory.cleanup()
    assert not root.exists() and root.parent.is_dir()


def test_live_heartbeat_rejects_disk_mount_before_creating_runtime_state(tmp_path, monkeypatch):
    original = Path.read_text
    def mountinfo(path, *args, **kwargs):
        if path == Path("/proc/self/mountinfo"):
            return "29 23 8:1 / / rw - ext4 /dev/root rw\n"
        return original(path, *args, **kwargs)
    monkeypatch.setattr(Path, "read_text", mountinfo)
    with pytest.raises(RuntimeError, match="verified tmpfs"):
        independent_abort.create_live_heartbeat_directory(tmp_path)
    assert list(tmp_path.iterdir()) == []


def test_live_heartbeat_uses_longest_matching_mount_not_outer_tmpfs(tmp_path, monkeypatch):
    original = Path.read_text
    def mountinfo(path, *args, **kwargs):
        if path == Path("/proc/self/mountinfo"):
            return ("29 23 0:1 / / rw - tmpfs tmpfs rw\n"
                    f"30 29 8:1 / {tmp_path} rw - ext4 /dev/nested rw\n")
        return original(path, *args, **kwargs)
    monkeypatch.setattr(Path, "read_text", mountinfo)
    with pytest.raises(RuntimeError, match="verified tmpfs"):
        independent_abort.create_live_heartbeat_directory(tmp_path)
    assert list(tmp_path.iterdir()) == []


def test_live_heartbeat_rejects_unverifiable_mount_metadata(tmp_path, monkeypatch):
    original = Path.read_text
    def mountinfo(path, *args, **kwargs):
        if path == Path("/proc/self/mountinfo"):
            return "incomplete mount information\n"
        return original(path, *args, **kwargs)
    monkeypatch.setattr(Path, "read_text", mountinfo)
    with pytest.raises(RuntimeError, match="verified tmpfs"):
        independent_abort.create_live_heartbeat_directory(tmp_path)
    assert list(tmp_path.iterdir()) == []


def test_abort_module_import_does_not_load_numerical_dependencies():
    import subprocess
    import sys
    from pathlib import Path

    source_path = str(Path(independent_abort.__file__).resolve().parents[1])
    check = """
import sys

sys.path.insert(0, sys.argv[1])
from robot_aplus_rl.independent_abort import write_json_atomic
assert callable(write_json_atomic)
assert not {"numpy", "gymnasium", "yaml", "robot_aplus_rl.navigation_env"} & sys.modules.keys()
from robot_aplus_rl import EnvConfig, Navigation2DEnv, load_env_config
from robot_aplus_rl.config import EnvConfig as OriginalConfig
from robot_aplus_rl.navigation_env import Navigation2DEnv as OriginalEnv
assert EnvConfig is OriginalConfig and Navigation2DEnv is OriginalEnv
assert callable(load_env_config)
"""
    result = subprocess.run(
        [sys.executable, "-c", check, source_path],
        capture_output=True, text=True, timeout=15, check=False,
    )
    assert result.returncode == 0, result.stderr
