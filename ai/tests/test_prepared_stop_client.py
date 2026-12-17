"""Reject forged, incomplete or unmatched native stop acknowledgements."""
import copy
import io
import json
from pathlib import Path
from types import SimpleNamespace
import pytest
from robot_aplus_rl.prepared_stop_client import (
    PreparedStopClient, read_stop_events, validate_stop_evidence,
)

SERVICE = "/model/robot_aplus/command_watchdog/stop_event"


def evidence():
    common = {"clock": "CLOCK_MONOTONIC", "boot_id": "boot-a", "pid": 123,
              "tid": 123, "service": SERVICE, "timeout_ms": 1500}
    fields = [
        {"event": "stop_client_start", "single_use": True},
        {"event": "stop_probe_result", "request_data": "", "request_executed": True,
         "service_success": True, "response_data": "invalid_stop_event", "ready": True,
         "retry_count": 0, "started_ns": 102, "completed_ns": 105},
        {"event": "stop_client_ready", "read_only_probe": True},
        {"event": "stop_request_start", "event_id": "stop-1", "retry_count": 0},
        {"event": "stop_request_result", "event_id": "stop-1", "retry_count": 0,
         "request_executed": True, "service_success": True, "response_data": "stop-1",
         "accepted": True, "started_ns": 130, "completed_ns": 140, "latency_ns": 10},
    ]
    times = [101, 110, 120, 130, 140]
    return [{**common, **field, "sequence": index + 1, "monotonic_ns": times[index]}
            for index, field in enumerate(fields)]


def validate(rows, **kwargs):
    return validate_stop_evidence(
        rows, pid=123, boot_id="boot-a", service=SERVICE, started_ns=100,
        observed_ns=150, event_id="stop-1", sent_ns=125, returncode=0, **kwargs,
    )


def test_read_only_ready_and_exact_response_are_separate_requirements():
    rows = evidence()
    assert validate_stop_evidence(rows[:3], pid=123, boot_id="boot-a", service=SERVICE,
                                  started_ns=100, observed_ns=125)["read_only_probe"] is True
    assert validate(rows)["response_data"] == "stop-1"


@pytest.mark.parametrize("index,field,value", [
    (1, "request_data", "arm"), (1, "response_data", "stop-1"),
    (1, "request_executed", False), (1, "service_success", 1),
    (2, "boot_id", "old-boot"), (2, "pid", 999), (2, "tid", 124),
    (2, "clock", "CLOCK_REALTIME"), (2, "service", "/rogue"),
    (2, "monotonic_ns", 90), (2, "timeout_ms", 2000),
    (3, "event_id", "other-stop"), (3, "retry_count", 1),
    (4, "response_data", "other-stop"), (4, "request_executed", False),
    (4, "service_success", False), (4, "accepted", False), (4, "retry_count", 1),
    (4, "started_ns", 124), (4, "completed_ns", 151), (4, "latency_ns", 11),
    (4, "sequence", 9),
])
def test_untrusted_identity_probe_response_and_timing_fail_closed(index, field, value):
    rows = evidence()
    rows[index][field] = value
    with pytest.raises(RuntimeError):
        validate(rows)


def test_incomplete_or_duplicate_result_never_passes():
    with pytest.raises(RuntimeError):
        validate(evidence()[:-1])
    with pytest.raises(RuntimeError):
        validate(evidence() + [copy.deepcopy(evidence()[-1])])


def test_partial_line_is_not_counted_as_complete(tmp_path):
    path = tmp_path / "trace.jsonl"
    rows = evidence()
    path.write_text("".join(json.dumps(row) + "\n" for row in rows[:3]) + '{"event":')
    assert len(read_stop_events(path)) == 3
    path.write_text('{"sequence":1}\nnot-json\n')
    with pytest.raises(RuntimeError, match="malformed"):
        read_stop_events(path)


def test_event_gap_is_not_accepted(tmp_path):
    path = tmp_path / "trace.jsonl"
    path.write_text('{"sequence":2}\n')
    with pytest.raises(RuntimeError, match="incomplete"):
        read_stop_events(path)


def test_send_is_single_use_even_if_pipe_write_fails():
    client = object.__new__(PreparedStopClient)
    client.sent_ns = None
    client.ready = lambda: True
    class BrokenPipe:
        def write(self, token):
            raise BrokenPipeError("injected")
    client.process = SimpleNamespace(stdin=BrokenPipe())
    with pytest.raises(BrokenPipeError):
        client.send("stop-1")
    with pytest.raises(RuntimeError, match="single-use"):
        client.send("stop-1")


@pytest.mark.parametrize("token", ["", "a"*65, "stop\narm", "stop with space", None])
def test_invalid_trigger_is_rejected_before_using_pipe(token):
    client = object.__new__(PreparedStopClient)
    client.sent_ns = None
    with pytest.raises(ValueError):
        client.send(token)
