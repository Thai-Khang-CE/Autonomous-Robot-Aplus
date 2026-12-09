import json
import pytest
from robot_aplus_rl.watchdog_readiness_probe import validate_probe_result

SERVICE = "/model/robot_aplus/command_watchdog/estop"

def evidence():
    common = {"clock": "CLOCK_MONOTONIC", "boot_id": "boot-a", "pid": 123,
              "tid": 123, "service": SERVICE, "request_data": False, "timeout_ms": 1500}
    return [{**common, "event": "probe_start", "monotonic_ns": 101},
            {**common, "event": "probe_result", "started_ns": 101, "requested_ns": 102,
             "completed_ns": 104, "request_executed": True, "service_success": True,
             "response_data": False, "response_bytes": 0, "ready": True}]

def validate(rows, returncode=0):
    return validate_probe_result("\n".join(json.dumps(r) for r in rows),
        returncode=returncode, expected_pid=123, boot_id="boot-a", service=SERVICE,
        started_ns=100, completed_ns=105)

def test_successful_empty_false_protobuf_response_is_healthy():
    assert validate(evidence())["response_data"] is False

@pytest.mark.parametrize("field,value", [
    ("request_executed", False), ("service_success", False),
    ("response_data", True), ("ready", False), ("service_success", 1),
])
def test_transport_and_service_failures_or_latched_state_never_authorize(field, value):
    rows=evidence(); rows[1][field]=value
    with pytest.raises(RuntimeError, match="rejected"):
        validate(rows)

@pytest.mark.parametrize("field,value", [
    ("boot_id", "old-boot"), ("pid", 456), ("tid", 456),
    ("service", "/wrong"), ("request_data", True), ("timeout_ms", 3000),
    ("clock", "CLOCK_REALTIME"),
])
def test_foreign_identity_or_mutating_request_fails_closed(field, value):
    rows=evidence(); rows[1][field]=value
    with pytest.raises(RuntimeError, match="mismatch"):
        validate(rows)

@pytest.mark.parametrize("field,value", [("started_ns",99),("completed_ns",106),("requested_ns",105)])
def test_stale_or_incomparable_probe_timestamps_fail_closed(field,value):
    rows=evidence(); rows[1][field]=value
    with pytest.raises(RuntimeError, match="clock boundary"):
        validate(rows)

def test_nonzero_exit_is_rejected_even_with_success_json():
    with pytest.raises(RuntimeError,match="rejected"):
        validate(evidence(),3)

def test_incomplete_abrupt_exit_log_is_rejected():
    with pytest.raises(RuntimeError,match="incomplete"):
        validate(evidence()[:1])
