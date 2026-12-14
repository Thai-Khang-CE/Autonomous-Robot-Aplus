import json

import pytest

from robot_aplus_rl.zero_command_session_observation import (
    SupervisorSessionObservationError, ZeroCommandSessionObservation,
)
from test_supervisor_session_monitor import row


def observer(path, **kwargs):
    metadata = dict(boot_id="boot", supervisor_pid=71, supervisor_clock_epoch=3,
                    requested_monotonic_ns=100, command_cutoff_sim_ns=120_000_000_000,
                    native_timeout_sim_ns=121_000_000_000)
    return ZeroCommandSessionObservation(path, metadata, clock=kwargs.get("clock", lambda: 1_000_000))


def append(path, *records):
    with path.open("a", encoding="utf-8") as stream:
        for record in records:
            stream.write(json.dumps(record) + "\n")


def active(path):
    append(path, row(), row("scheduled_simulation_stop_accepted", 120),
           row("terminal_cutoff_confirmed", 130))
    probe = observer(path)
    probe.poll()
    probe.require_initial_evidence()
    assert probe.has_initial_evidence
    return probe


def test_missing_initial_evidence_does_not_authorize_an_empty_caught_up_file(tmp_path):
    path = tmp_path / "trace.jsonl"
    path.touch()
    probe = observer(path)
    probe.poll()
    assert probe.snapshot()["coverage"]["is_caught_up"]
    assert not probe.has_initial_evidence
    with pytest.raises(SupervisorSessionObservationError, match="missing_initial_session_evidence"):
        probe.require_initial_evidence()
    assert probe.snapshot()["authorizes_control"] is False


def test_new_source_invalidation_is_reported_before_terminal_latch(tmp_path):
    path = tmp_path / "trace.jsonl"
    probe = active(path)
    append(path, row("supervisor_session_invalidated", 140, arm_clock_epoch=3,
                     reason="downstream_stop", evaluated_at=10.454117468,
                     downstream_source_at=10.1),
           row("scheduled_simulation_stop_latched", 150, clock_valid=False,
               simulation_time_ns=113_780_000_000))
    with pytest.raises(SupervisorSessionObservationError) as raised:
        probe.poll()
    assert raised.value.record["failure"]["code"] == "supervisor_session_invalidated"
    assert raised.value.record["failure"]["details"]["downstream_source_age_ms"] == pytest.approx(354.117468)
    append(path, row(stamp=160, sequence=2))
    with pytest.raises(SupervisorSessionObservationError):
        probe.poll()


def test_expected_terminal_cutoff_is_observation_only(tmp_path):
    path = tmp_path / "trace.jsonl"
    probe = active(path)
    append(path, row("scheduled_simulation_stop_latched", 140))
    probe.poll()
    probe.require_terminal_evidence()
    assert probe.snapshot()["state"] == "expected_terminal_stop_observed"
    assert probe.snapshot()["authorizes_control"] is False


def test_file_failure_is_not_hidden_by_previously_valid_session(tmp_path):
    path = tmp_path / "trace.jsonl"
    probe = active(path)
    path.unlink()
    with pytest.raises(SupervisorSessionObservationError, match="trace_io_error"):
        probe.poll()


def test_read_completion_time_is_used_for_appends_during_read(tmp_path):
    path = tmp_path / "trace.jsonl"
    append(path, row(), row("scheduled_simulation_stop_accepted", 120),
           row("terminal_cutoff_confirmed", 130))
    times = iter((105, 150, 151))
    probe = observer(path, clock=lambda: next(times))
    probe.poll()
    probe.require_initial_evidence()
    assert probe.has_initial_evidence


def test_partial_appended_line_remains_pending_until_complete(tmp_path):
    path = tmp_path / "trace.jsonl"
    probe = active(path)
    encoded = json.dumps(row("scheduled_simulation_stop_latched", 140)) + "\n"
    with path.open("a") as stream:
        stream.write(encoded[:25])
    probe.poll()
    assert probe.snapshot()["coverage"]["has_partial_line"]
    with path.open("a") as stream:
        stream.write(encoded[25:])
    probe.poll()
    probe.require_terminal_evidence()


def test_reads_existing_backlog_before_waiting_for_new_records(tmp_path):
    path = tmp_path / "trace.jsonl"
    append(path, *({"event": "non_session", "pad": "x" * 30}
                  for _ in range(896)), row(), row("scheduled_simulation_stop_accepted", 120),
           row("terminal_cutoff_confirmed", 130))
    probe = observer(path)
    for _ in range(7):
        probe.poll()
        assert probe.has_readable_backlog
        assert not probe.has_initial_evidence
    probe.poll()
    assert not probe.has_readable_backlog
    probe.require_initial_evidence()


def test_does_not_spin_on_an_incomplete_line_waiting_for_the_writer(tmp_path):
    path = tmp_path / "trace.jsonl"
    path.write_text('{"event":')
    probe = observer(path)
    probe.poll()
    assert probe.snapshot()["coverage"]["has_partial_line"]
    assert not probe.has_readable_backlog
    assert not probe.has_initial_evidence
