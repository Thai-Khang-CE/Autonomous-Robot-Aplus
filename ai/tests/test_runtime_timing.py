import gc
import json

import pytest

from robot_aplus_rl import runtime_timing


@pytest.fixture
def recorder(tmp_path):
    value = runtime_timing.RuntimeTimingRecorder(tmp_path / "timing.json", capacity=3)
    try:
        yield value
    finally:
        value.close()


def test_phase_records_elapsed_and_thread_cpu_as_distinct_domains(recorder, monkeypatch):
    wall = iter((100, 900))
    cpu = iter((20, 30))
    monkeypatch.setattr(runtime_timing, "monotonic_ns", lambda: next(wall))
    monkeypatch.setattr(runtime_timing, "thread_time_ns", lambda: next(cpu))
    assert recorder.measure("input_snapshot", lambda value: value + 1, 2) == 3
    recorder.close()
    result = json.loads(recorder.output.read_text())
    row = result["operations"][0]
    assert row[1] == "input_snapshot"
    assert row[3:7] == [100, 900, 20, 30]
    assert row[7] is True
    assert result["clock"] == "CLOCK_MONOTONIC"


def test_phase_exception_is_preserved_and_recorded(recorder):
    def broken():
        raise RuntimeError("diagnostic fault")
    with pytest.raises(RuntimeError, match="diagnostic fault"):
        recorder.measure("health_warning_log", broken)
    recorder.close()
    row = json.loads(recorder.output.read_text())["operations"][0]
    assert row[1] == "health_warning_log" and row[-1] is False


def test_recent_window_evictions_are_explicit(recorder):
    for index in range(5):
        recorder.measure("operation", lambda value: value, index)
    recorder.close()
    result = json.loads(recorder.output.read_text())
    assert result["operation_count"] == 5
    assert result["old_operation_records_evicted"] == 2
    assert [row[0] for row in result["operations"]] == [3, 4, 5]


def test_gc_observation_never_changes_collection_configuration(recorder):
    before = (gc.isenabled(), gc.get_threshold(), gc.get_freeze_count())
    gc.collect(0)
    assert (gc.isenabled(), gc.get_threshold(), gc.get_freeze_count()) == before
    recorder.close()
    result = json.loads(recorder.output.read_text())
    assert result["gc_count"] >= 1
    assert any(row[2] == 0 for row in result["gc_events"])
    assert recorder._gc_callback not in gc.callbacks


def test_diagnostics_are_disabled_without_explicit_environment(monkeypatch):
    monkeypatch.delenv("ROBOT_APLUS_SUPERVISOR_TIMING_PATH", raising=False)
    before = list(gc.callbacks)
    assert runtime_timing.RuntimeTimingRecorder.from_environment() is None
    assert gc.callbacks == before


def test_invalid_capacity_rejects_before_registering_gc_callback(tmp_path):
    before = list(gc.callbacks)
    with pytest.raises(ValueError, match="positive integer"):
        runtime_timing.RuntimeTimingRecorder(tmp_path / "invalid.json", capacity=0)
    assert gc.callbacks == before


def test_whole_window_extrema_survive_recent_record_eviction(recorder, monkeypatch):
    wall = iter((100, 900, 1000, 1010, 2000, 2020, 3000, 3030))
    cpu = iter((10, 11, 20, 21, 30, 50, 60, 61))
    monkeypatch.setattr(runtime_timing, "monotonic_ns", lambda: next(wall))
    monkeypatch.setattr(runtime_timing, "thread_time_ns", lambda: next(cpu))
    for _ in range(4):
        recorder.measure("publish", lambda: None)
    recorder.close()
    result = json.loads(recorder.output.read_text())
    assert result["old_operation_records_evicted"] == 1
    summary, = result["whole_window_operation_summaries"]
    assert summary["count"] == 4
    assert summary["elapsed_total_ns"] == 860
    assert summary["thread_cpu_total_ns"] == 23
    assert summary["max_elapsed_record"][0] == 1
    assert summary["max_thread_cpu_record"][0] == 3
    assert summary["failed_count"] == 0


def test_whole_window_summary_retains_failures_and_distinct_operations(recorder):
    recorder.measure("healthy", lambda: None)
    def broken():
        raise RuntimeError("sample failure")
    with pytest.raises(RuntimeError, match="sample failure"):
        recorder.measure("broken", broken)
    recorder.close()
    summaries = {row["operation"]: row for row in json.loads(
        recorder.output.read_text())["whole_window_operation_summaries"]}
    assert summaries["healthy"]["failed_count"] == 0
    assert summaries["broken"]["failed_count"] == 1
    assert summaries["broken"]["max_elapsed_record"][-1] is False
