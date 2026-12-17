import json
from pathlib import Path
from time import thread_time_ns

import pytest

from robot_aplus_rl import independent_abort
from robot_aplus_rl.atomic_write_trace import observe_heartbeat_writes
from robot_aplus_rl.runtime_timing import RuntimeTimingRecorder


@pytest.mark.parametrize("durable", [False, True])
def test_observed_write_preserves_atomic_payload_and_records_real_operations(tmp_path, monkeypatch, durable):
    original = independent_abort.write_json_atomic
    path = tmp_path / "heartbeat.json"
    original(path, {"sequence": 1})
    fsync_calls = []
    monkeypatch.setattr("robot_aplus_rl.atomic_write_trace.os.fsync", lambda fd: fsync_calls.append(fd))
    recorder = RuntimeTimingRecorder(tmp_path / "phases.json")
    try:
        with observe_heartbeat_writes(recorder):
            independent_abort.write_json_atomic(path, {"sequence": 2}, durable=durable)
    finally:
        recorder.close()
    assert independent_abort.write_json_atomic is original
    assert json.loads(path.read_text()) == {"sequence": 2}
    assert not list(tmp_path.glob("*.tmp"))
    assert len(fsync_calls) == int(durable)
    data = json.loads(recorder.output.read_text())
    names = [row[1] for row in data["operations"]]
    assert names[:4] == ["heartbeat_atomic_path", "heartbeat_atomic_open", "heartbeat_atomic_json_dump", "heartbeat_atomic_flush"]
    assert names[-2:] == ["heartbeat_atomic_close", "heartbeat_atomic_replace"]
    assert ("heartbeat_atomic_fsync" in names) is durable
    assert all(row[-1] for row in data["operations"])


def test_json_encoding_error_keeps_old_payload_closes_stream_and_restores_helper(tmp_path):
    path = tmp_path / "heartbeat.json"
    original = independent_abort.write_json_atomic
    original(path, {"sequence": 1})
    recorder = RuntimeTimingRecorder(tmp_path / "phases.json")
    try:
        with pytest.raises(TypeError):
            with observe_heartbeat_writes(recorder):
                independent_abort.write_json_atomic(path, {"bad": object()}, durable=False)
    finally:
        recorder.close()
    assert independent_abort.write_json_atomic is original
    assert json.loads(path.read_text()) == {"sequence": 1}
    rows = json.loads(recorder.output.read_text())["operations"]
    assert [row[1] for row in rows if not row[-1]] == ["heartbeat_atomic_json_dump"]
    assert rows[-1][1] == "heartbeat_atomic_close" and rows[-1][-1]
    assert not any(row[1] == "heartbeat_atomic_replace" for row in rows)


def test_rename_error_propagates_and_keeps_previous_payload(tmp_path, monkeypatch):
    path = tmp_path / "heartbeat.json"
    independent_abort.write_json_atomic(path, {"sequence": 1})
    recorder = RuntimeTimingRecorder(tmp_path / "phases.json")
    def fail_replace(*args):
        raise PermissionError("injected rename failure")
    monkeypatch.setattr("robot_aplus_rl.atomic_write_trace.os.replace", fail_replace)
    try:
        with pytest.raises(PermissionError, match="rename failure"):
            with observe_heartbeat_writes(recorder):
                independent_abort.write_json_atomic(path, {"sequence": 2}, durable=False)
    finally:
        recorder.close()
    assert json.loads(path.read_text()) == {"sequence": 1}
    row = json.loads(recorder.output.read_text())["operations"][-1]
    assert row[1] == "heartbeat_atomic_replace" and not row[-1]


def test_trace_assigns_injected_cpu_work_to_the_actual_encoding_phase(tmp_path, monkeypatch):
    original_dump = json.dump
    def busy_dump(value, stream, **kwargs):
        started = thread_time_ns()
        while thread_time_ns() - started < 5_000_000:
            pass
        return original_dump(value, stream, **kwargs)
    recorder = RuntimeTimingRecorder(tmp_path / "phases.json")
    monkeypatch.setattr("robot_aplus_rl.atomic_write_trace.json.dump", busy_dump)
    try:
        with observe_heartbeat_writes(recorder):
            independent_abort.write_json_atomic(tmp_path / "heartbeat.json", {"sequence": 1}, durable=False)
    finally:
        monkeypatch.undo()
        recorder.close()
    rows = json.loads(recorder.output.read_text())["operations"]
    dump = next(row for row in rows if row[1] == "heartbeat_atomic_json_dump")
    assert dump[6] - dump[5] >= 5_000_000
    assert dump[4] - dump[3] > 0


def test_diagnostic_does_not_trace_other_atomic_files_or_allow_nested_installation(tmp_path):
    recorder = RuntimeTimingRecorder(tmp_path / "phases.json")
    try:
        with observe_heartbeat_writes(recorder):
            independent_abort.write_json_atomic(tmp_path / "trigger.json", {"event_id": "stop"}, durable=False)
            with pytest.raises(RuntimeError, match="already installed"):
                with observe_heartbeat_writes(recorder):
                    pass
    finally:
        recorder.close()
    assert json.loads(recorder.output.read_text())["operation_count"] == 0


@pytest.mark.parametrize("clock_values,expected_message,expected_phases", [
    ((250,), "before refresh", 0),
    ((100, 350), "during refresh", 6),
])
def test_instrumented_refresh_preserves_lease_failure_and_never_rearms(
    tmp_path, monkeypatch, clock_values, expected_message, expected_phases
):
    times = iter(clock_values)
    monkeypatch.setattr(independent_abort, "monotonic_ns", lambda: next(times))
    recorder = RuntimeTimingRecorder(tmp_path / "phases.json")
    original = independent_abort.write_json_atomic
    try:
        with observe_heartbeat_writes(recorder):
            with pytest.raises(RuntimeError, match=expected_message):
                independent_abort.refresh_heartbeat(
                    tmp_path / "heartbeat.json", {"sequence": 1}, 0, lease_ns=250
                )
    finally:
        recorder.close()
    assert independent_abort.write_json_atomic is original
    assert json.loads(recorder.output.read_text())["operation_count"] == expected_phases
