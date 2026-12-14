import json
import os
import time

from robot_aplus_rl.gz_topology_probe_trace import (
    GazeboTopologyParentReadTrace, GazeboTopologyQueryTrace,
)


def test_query_trace_flushes_start_before_call_and_records_wall_and_thread_cpu(tmp_path):
    output = tmp_path / "topology.jsonl"
    trace = GazeboTopologyQueryTrace(str(output))

    def query():
        rows = [json.loads(line) for line in output.read_text(encoding="utf-8").splitlines()]
        assert rows[-1]["event"] == "query_start"
        time.sleep(0.01)
        return 1

    try:
        assert trace.query("/world/aplus/clock", 7, query) == 1
    finally:
        trace.close()

    rows = [json.loads(line) for line in output.read_text(encoding="utf-8").splitlines()]
    assert [row["event"] for row in rows] == ["query_start", "query_complete"]
    start, complete = rows
    assert start["probe_sequence"] == complete["probe_sequence"] == 7
    assert start["pid"] == complete["pid"] > 0
    assert start["tid"] == complete["tid"] > 0
    assert start["boot_id"] == complete["boot_id"]
    assert "NSpid" in start["pid_namespace_ids"]
    assert "NSpid" in start["thread_namespace_ids"]
    assert complete["outcome"] == "ok"
    assert complete["publisher_count"] == 1
    assert complete["elapsed_wall_ns"] >= complete["elapsed_thread_cpu_ns"] >= 0
    assert complete["pre_query_trace_wall_ns"] >= 0


def test_query_exception_stays_zero_and_is_recorded(tmp_path):
    output = tmp_path / "topology.jsonl"
    trace = GazeboTopologyQueryTrace(str(output))

    def query():
        raise TimeoutError("topic graph query timed out")

    try:
        assert trace.query("/world/aplus/clock", 2, query) == 0
    finally:
        trace.close()

    rows = [json.loads(line) for line in output.read_text(encoding="utf-8").splitlines()]
    assert len(rows) == 2
    assert rows[-1]["event"] == "query_complete"
    assert rows[-1]["outcome"] == "exception"
    assert rows[-1]["exception_type"] == "TimeoutError"
    assert rows[-1]["exception_message"] == "topic graph query timed out"


def test_disabled_trace_preserves_query_result_without_creating_file(tmp_path):
    output = tmp_path / "must_not_exist.jsonl"
    trace = GazeboTopologyQueryTrace(None)

    assert not trace.enabled
    assert trace.query("/world/aplus/clock", 1, lambda: 1) == 1
    assert not output.exists()


def test_disabled_trace_preserves_fail_closed_exception_result():
    trace = GazeboTopologyQueryTrace(None)

    assert trace.query(
        "/world/aplus/clock", 1, lambda: (_ for _ in ()).throw(RuntimeError("failed")),
    ) == 0


def test_unusable_diagnostic_path_does_not_change_query_result():
    trace = GazeboTopologyQueryTrace("/dev/null/unwritable/trace.jsonl")

    assert not trace.enabled
    assert trace.query("/world/aplus/clock", 1, lambda: 1) == 1


def test_parent_read_trace_records_pipe_receipt_and_scheduler_deltas(tmp_path):
    output = tmp_path / "parent.jsonl"
    trace = GazeboTopologyParentReadTrace(str(output))

    try:
        assert trace.enabled
        trace.record(
            probe_sequence=13,
            read_started_monotonic_ns=100,
            line_received_monotonic_ns=2_000_000_100,
            read_started_thread_cpu_ns=300,
            line_received_thread_cpu_ns=700,
            schedstat_before=(10, 20, 3),
            schedstat_after=(410, 1_999_999_620, 4),
            parse_outcome="accepted",
            child_checked_at_monotonic_s=2.0,
            publisher_count=1,
            state_applied_monotonic_ns=2_000_001_000,
        )
    finally:
        trace.close()

    record = json.loads(output.read_text(encoding="utf-8").splitlines()[0])
    assert record["event"] == "parent_stdout_read"
    assert record["probe_sequence"] == 13
    assert record["elapsed_wall_ns"] == 2_000_000_000
    assert record["elapsed_thread_cpu_ns"] == 400
    assert record["schedstat_delta"] == {
        "runtime_ns": 400,
        "runqueue_wait_ns": 1_999_999_600,
        "timeslices": 1,
    }
    assert record["parse_outcome"] == "accepted"
    assert record["publisher_count"] == 1
    assert record["state_applied_monotonic_ns"] == 2_000_001_000


def test_parent_read_trace_disabled_by_default_and_ignores_bad_path(monkeypatch):
    monkeypatch.delenv("ROBOT_APLUS_GZ_TOPOLOGY_PARENT_TRACE_PATH", raising=False)
    trace = GazeboTopologyParentReadTrace.from_environment()
    assert not trace.enabled
    trace.record(
        probe_sequence=1,
        read_started_monotonic_ns=1,
        line_received_monotonic_ns=2,
        read_started_thread_cpu_ns=1,
        line_received_thread_cpu_ns=2,
        schedstat_before=None,
        schedstat_after=None,
        parse_outcome="accepted",
    )

    invalid = GazeboTopologyParentReadTrace("/dev/null/no/parent.jsonl")
    assert not invalid.enabled


def test_environment_trace_paths_can_be_unique_per_process(tmp_path, monkeypatch):
    query_template = str(tmp_path / "query-{pid}.jsonl")
    parent_template = str(tmp_path / "parent-{pid}.jsonl")
    monkeypatch.setenv("ROBOT_APLUS_GZ_TOPOLOGY_TRACE_PATH", query_template)
    monkeypatch.setenv("ROBOT_APLUS_GZ_TOPOLOGY_PARENT_TRACE_PATH", parent_template)

    query_trace = GazeboTopologyQueryTrace.from_environment()
    parent_trace = GazeboTopologyParentReadTrace.from_environment()
    assert query_trace.enabled
    assert parent_trace.enabled
    try:
        assert query_trace.query("/world/aplus/clock", 1, lambda: 1) == 1
        parent_trace.record(
            probe_sequence=1,
            read_started_monotonic_ns=1,
            line_received_monotonic_ns=2,
            read_started_thread_cpu_ns=1,
            line_received_thread_cpu_ns=2,
            schedstat_before=None,
            schedstat_after=None,
            parse_outcome="accepted",
        )
    finally:
        query_trace.close()
        parent_trace.close()

    pid = os.getpid()
    assert (tmp_path / f"query-{pid}.jsonl").is_file()
    assert (tmp_path / f"parent-{pid}.jsonl").is_file()
