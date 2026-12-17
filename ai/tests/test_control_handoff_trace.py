import pytest

from robot_aplus_rl import control_handoff_trace as trace


def test_handoff_records_wall_and_thread_cpu_independently(monkeypatch):
    wall = iter((100, 500))
    cpu = iter((20, 25))
    monkeypatch.setattr(trace, "monotonic_ns", lambda: next(wall))
    monkeypatch.setattr(trace, "thread_time_ns", lambda: next(cpu))
    records = []
    assert trace.measure_handoff(records, "fsync", lambda x: x + 1, 2) == 3
    assert records == [{"sequence": 1, "operation": "fsync", "clock": "CLOCK_MONOTONIC",
                        "started_ns": 100, "completed_ns": 500,
                        "thread_cpu_started_ns": 20, "thread_cpu_finished_ns": 25,
                        "succeeded": True}]


def test_failed_operation_keeps_its_boundary_and_exception():
    records = []
    def failed_write():
        raise OSError("write interrupted")
    with pytest.raises(OSError, match="write interrupted"):
        trace.measure_handoff(records, "receipt_write", failed_write)
    assert records[0]["operation"] == "receipt_write" and not records[0]["succeeded"]
    assert records[0]["completed_ns"] >= records[0]["started_ns"]
