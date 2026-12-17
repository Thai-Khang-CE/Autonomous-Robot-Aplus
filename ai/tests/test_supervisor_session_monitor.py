"""Pure fixtures and read-only replay; no ROS/Gazebo imports or initialization."""

import json
from pathlib import Path
from time import monotonic_ns, perf_counter_ns, process_time_ns

import pytest

from robot_aplus_rl.supervisor_session_monitor import (
    BoundedJsonlReader,
    SupervisorSessionMonitor,
    TerminalDrainSession,
)


def contract(**changes):
    values = dict(boot_id="boot", supervisor_pid=71, supervisor_epoch=3,
                  post_arm_monotonic_ns=100, command_cutoff_sim_ns=120_000_000_000,
                  native_timeout_sim_ns=121_000_000_000)
    return TerminalDrainSession(**(values | changes))


def row(name="supervisor_decision", stamp=110, **changes):
    values = dict(event=name, clock="CLOCK_MONOTONIC", monotonic_ns=stamp,
                  pid=71, boot_id="boot", emitter_pid=71, emitter_boot_id="boot", epoch=3)
    if name == "supervisor_decision":
        values.update(sequence=1, evaluated_at=10.4, downstream_source_at=10.1,
                      reason="forwarded", has_arm_authorization=True,
                      has_active_arm_session=True, sim_time=1.0,
                      output_linear=0.0, output_angular=0.0)
    if name.startswith("scheduled_simulation_stop") or name == "terminal_cutoff_confirmed":
        values.update(simulation_deadline_ns=120_000_000_000, simulation_time_ns=1_000_000_000)
    if name == "scheduled_simulation_stop_latched":
        values.update(clock_valid=True, simulation_time_ns=120_000_000_000)
    return values | changes


def feed(monitor, *records):
    for record in records:
        monitor.observe(record, observed_monotonic_ns=1_000_000)


def active_monitor():
    monitor = SupervisorSessionMonitor(contract())
    feed(monitor, row(), row("scheduled_simulation_stop_accepted", 120),
         row("terminal_cutoff_confirmed", 130))
    monitor.require_initial_evidence(observed_monotonic_ns=140)
    assert monitor.failure is None
    return monitor


def encoded(record):
    return (json.dumps(record, separators=(",", ":")) + "\n").encode("utf-8")


@pytest.mark.parametrize("changes", [dict(scope="goal_success"), dict(post_arm_monotonic_ns=0),
                                   dict(supervisor_pid=True), dict(supervisor_epoch=-1),
                                   dict(command_cutoff_sim_ns=121_000_000_000),
                                   dict(native_timeout_sim_ns=False), dict(boot_id="")])
def test_contract_rejects_missing_boundary_and_other_scopes(changes):
    with pytest.raises(ValueError):
        contract(**changes)


def test_absent_or_pre_boundary_authorization_remains_pending_then_fails():
    monitor = SupervisorSessionMonitor(contract())
    feed(monitor, row(stamp=99))
    assert monitor.state == "awaiting_initial_evidence"
    assert monitor.last_decision_monotonic_ns is None
    assert monitor.has_initial_authorization_evidence is False
    monitor.require_initial_evidence(observed_monotonic_ns=200)
    assert monitor.failure.code == "missing_initial_session_evidence"
    feed(monitor, row(stamp=210))
    assert monitor.state == "failed"


def test_missing_cutoff_confirmation_is_not_initial_coverage():
    monitor = SupervisorSessionMonitor(contract())
    feed(monitor, row(), row("scheduled_simulation_stop_accepted", 120))
    monitor.require_initial_evidence(observed_monotonic_ns=200)
    assert monitor.failure.code == "missing_initial_session_evidence"
    assert monitor.failure.details["has_cutoff_confirmation"] is False


def test_first_authorization_at_cutoff_cannot_fill_missing_active_window():
    monitor = SupervisorSessionMonitor(contract())
    feed(monitor, row(sim_time=120.0))
    assert monitor.failure.code == "initial_authorization_outside_active_window"


def test_expected_cutoff_permits_only_subsequent_terminal_session_loss():
    monitor = active_monitor()
    feed(monitor, row("scheduled_simulation_stop_latched", 140),
         row(stamp=150, sequence=2, has_arm_authorization=False,
             has_active_arm_session=False, reason="emergency_stop", sim_time=120.0))
    monitor.require_terminal_evidence(observed_monotonic_ns=200)
    assert monitor.failure is None
    assert monitor.state == "expected_terminal_stop_observed"


def test_authorization_after_terminal_stop_is_not_a_recovery():
    monitor = active_monitor()
    feed(monitor, row("scheduled_simulation_stop_latched", 140), row(stamp=150, sequence=2))
    assert monitor.failure.code == "authorization_after_terminal_stop"


def test_decision_age_is_separate_evidence_and_never_renewed_by_an_empty_read():
    monitor = SupervisorSessionMonitor(contract())
    assert monitor.decision_age_ns(observed_monotonic_ns=200) is None
    feed(monitor, row())
    assert monitor.decision_age_ns(observed_monotonic_ns=200) == 90
    assert monitor.decision_age_ns(observed_monotonic_ns=300) == 190
    with pytest.raises(ValueError):
        monitor.decision_age_ns(observed_monotonic_ns=109)


@pytest.mark.parametrize("sim_ns,clock_valid", [
    (119_999_999_999, True), (120_000_000_000, False),
    (113_780_000_000, False), (121_000_000_000, True), (122_000_000_000, True),
])
def test_early_invalid_or_hard_timeout_latch_is_sticky_failure(sim_ns, clock_valid):
    monitor = active_monitor()
    original = row("scheduled_simulation_stop_latched", 140,
                   simulation_time_ns=sim_ns, clock_valid=clock_valid)
    feed(monitor, original)
    failure = monitor.failure
    assert failure.code == "unexpected_terminal_latch"
    assert failure.original_event == original
    feed(monitor, row("scheduled_simulation_stop_latched", 150))
    assert monitor.failure is failure
    assert monitor.state == "failed"


@pytest.mark.parametrize("field", ["has_arm_authorization", "has_active_arm_session"])
def test_loss_is_failure_despite_zero_outputs_and_apparently_fresh_other_observer(field):
    monitor = active_monitor()
    feed(monitor, row(stamp=140, sequence=2, **{field: False}, reason="downstream_stop",
                      evaluated_at=21840.465827468, downstream_source_at=21840.111710,
                      independent_observer_source_age_ms=9.557468))
    assert monitor.failure.code == "supervisor_session_lost"
    assert monitor.failure.details["downstream_source_age_ms"] == pytest.approx(354.117468)
    feed(monitor, row(stamp=150, sequence=3))
    assert monitor.state == "failed"


def test_legacy_first_latch_keeps_identity_time_and_one_following_loss_context():
    monitor = active_monitor()
    original = row("scheduled_simulation_stop_latched", 140,
                   simulation_time_ns=113_780_000_000, clock_valid=False)
    feed(monitor, original)
    observed_ns = monitor.failure.observed_monotonic_ns
    feed(monitor, row(stamp=150, sequence=2, reason="downstream_stop",
                      has_arm_authorization=False, has_active_arm_session=False,
                      evaluated_at=21840.465827468, downstream_source_at=21840.111710))
    assert monitor.failure.original_event == original
    assert monitor.failure.observed_monotonic_ns == observed_ns
    assert monitor.failure.details["reason"] == "downstream_stop"
    assert monitor.failure.details["downstream_source_age_ms"] == pytest.approx(354.117468)
    failure = monitor.failure
    feed(monitor, row(stamp=160, sequence=3, has_arm_authorization=False))
    assert monitor.failure is failure


def test_pre_clear_invalidation_is_immediate_and_retains_recorded_cause():
    monitor = active_monitor()
    record = row("supervisor_session_invalidated", 140, arm_clock_epoch=3,
                 reason="downstream_stop", evaluated_at=21840.465827468,
                 downstream_source_at=21840.111710, downstream_source_age_s=.354117468,
                 sim_time=113.780, clock_advanced_at=21840.46)
    feed(monitor, record)
    assert monitor.failure.code == "supervisor_session_invalidated"
    assert monitor.failure.original_event["downstream_source_age_s"] == .354117468
    assert monitor.failure.details["downstream_source_age_ms"] == pytest.approx(354.117468)


@pytest.mark.parametrize("arm_epoch", [None, 2, True])
def test_pre_clear_invalidation_preserves_expected_arm_epoch_association(arm_epoch):
    monitor = active_monitor()
    feed(monitor, row("supervisor_session_invalidated", 140, arm_clock_epoch=arm_epoch))
    assert monitor.failure.code == "trace_epoch_mismatch"


@pytest.mark.parametrize("changes", [
    dict(clock="ROS_SIMULATION_TIME"), dict(boot_id="other"), dict(emitter_boot_id="other"),
    dict(pid=72), dict(emitter_pid=72), dict(pid=True), dict(epoch=4), dict(epoch=True),
    dict(monotonic_ns=0), dict(monotonic_ns=1_000_001),
])
def test_relevant_identity_clock_epoch_and_time_mismatch_is_sticky(changes):
    monitor = active_monitor()
    feed(monitor, row(stamp=140, sequence=2, **changes))
    assert monitor.failure is not None
    failure = monitor.failure
    feed(monitor, row(stamp=150, sequence=2))
    assert monitor.failure is failure


def test_legacy_native_status_identity_is_not_supervisor_identity():
    monitor = active_monitor()
    feed(monitor, row("downstream_status", 140, pid=999, boot_id="native-boot"))
    assert monitor.failure is None
    assert monitor.last_relevant_monotonic_ns == 130


@pytest.mark.parametrize("sequence", [1, 0, 3, True, None])
def test_critical_decision_sequence_duplicates_regressions_and_gaps_fail(sequence):
    monitor = active_monitor()
    feed(monitor, row(stamp=140, sequence=sequence))
    assert monitor.failure.code == "decision_sequence_discontinuity"


@pytest.mark.parametrize("event", [
    row("terminal_cutoff_confirmed", 140), row("scheduled_simulation_stop_accepted", 140),
    row("stop_request_detected", 140), row("supervisor_shutdown", 140),
    row("scheduled_stop_latched", 140), row("arm_transition", 140, accepted=True),
    row(stamp=129, sequence=2), row(stamp=99, sequence=2),
])
def test_unexpected_or_duplicate_transitions_and_regressive_selected_time_fail(event):
    monitor = active_monitor()
    feed(monitor, event)
    assert monitor.failure is not None


def test_missing_latch_or_initial_authorization_cannot_pass_terminal_coverage():
    monitor = active_monitor()
    monitor.require_terminal_evidence(observed_monotonic_ns=200)
    assert monitor.failure.code == "missing_terminal_session_evidence"
    monitor = SupervisorSessionMonitor(contract())
    feed(monitor, row("scheduled_simulation_stop_accepted", 110),
         row("terminal_cutoff_confirmed", 120), row("scheduled_simulation_stop_latched", 130))
    assert monitor.failure.code == "missing_or_duplicate_terminal_evidence"


@pytest.mark.parametrize("changes", [dict(has_arm_authorization=1), dict(sim_time=float("nan")),
                                   dict(sim_time=10**400), dict(has_active_arm_session=None)])
def test_malformed_selected_decision_cannot_escape_as_an_exception(changes):
    monitor = active_monitor()
    feed(monitor, row(stamp=140, sequence=2, **changes))
    assert monitor.failure.code == "malformed_decision"


def test_reader_preserves_partial_utf8_lines_without_claiming_coverage(tmp_path):
    path = tmp_path / "trace.jsonl"
    record = dict(event="unselected", note="LiDAR \N{GREEK SMALL LETTER ALPHA}")
    data = (json.dumps(record, ensure_ascii=False) + "\n").encode()
    cut = data.index("α".encode()) + 1
    path.write_bytes(data[:cut])
    reader = BoundedJsonlReader(path)
    batch = reader.read(observed_monotonic_ns=1000)
    assert batch.records == () and batch.failure is None
    assert batch.has_partial_line and not batch.is_caught_up
    with path.open("ab") as stream:
        stream.write(data[cut:-1])
    assert reader.read(observed_monotonic_ns=1001).records == ()
    with path.open("ab") as stream:
        stream.write(b"\n")
    batch = reader.read(observed_monotonic_ns=1002)
    assert batch.records == (record,) and batch.is_caught_up
    assert reader.read(observed_monotonic_ns=1003).records == ()


def test_delayed_partial_session_loss_does_not_replace_first_observation_time(tmp_path):
    monitor = active_monitor()
    path = tmp_path / "trace.jsonl"
    data = encoded(row(stamp=140, sequence=2, has_arm_authorization=False))
    path.write_bytes(data[:-1])
    reader = BoundedJsonlReader(path)
    batch = reader.read(observed_monotonic_ns=200)
    assert batch.records == () and batch.is_caught_up is False
    assert monitor.last_decision_monotonic_ns == 110  # Evidence has not advanced.
    with path.open("ab") as stream:
        stream.write(b"\n")
    batch = reader.read(observed_monotonic_ns=300)
    for event in batch.records:
        monitor.observe(event, observed_monotonic_ns=300)
    assert monitor.failure.observed_monotonic_ns == 300
    assert monitor.failure.original_event["monotonic_ns"] == 140


@pytest.mark.parametrize("data", [b"{broken}\n", b"[]\n", b"{}\n", b"\n", b"\xff\n",
                                b'{"event":"x","event":"y"}\n',
                                b'{"event":"x","value":NaN}\n'])
def test_malformed_complete_records_produce_sticky_failure(tmp_path, data):
    path = tmp_path / "trace.jsonl"
    path.write_bytes(data)
    reader = BoundedJsonlReader(path)
    failure = reader.read(observed_monotonic_ns=1000).failure
    assert failure.code == "malformed_record"
    path.write_bytes(encoded(dict(event="later")))
    assert reader.read(observed_monotonic_ns=1001).failure is failure


@pytest.mark.parametrize("newline", [b"", b"\n"])
def test_oversized_record_retention_is_bounded_and_fails(tmp_path, newline):
    path = tmp_path / "trace.jsonl"
    path.write_bytes(b"x" * 1000 + newline)
    reader = BoundedJsonlReader(path, max_read_bytes=128, max_record_bytes=160)
    for index in range(10):
        batch = reader.read(observed_monotonic_ns=1000 + index)
        assert batch.bytes_read <= 128 and batch.buffered_bytes <= 288
        if batch.failure:
            break
    assert batch.failure.code == "record_too_large"


@pytest.mark.parametrize("fault", ["truncate", "replace", "rewrite", "truncate_unread"])
def test_reader_detects_truncation_replacement_and_cursor_rewrite(tmp_path, fault):
    path = tmp_path / "trace.jsonl"
    path.write_bytes(encoded(dict(event="first")) * 100)
    reader = BoundedJsonlReader(path, max_read_bytes=128, max_events=1)
    batch = reader.read(observed_monotonic_ns=1000)
    assert batch.failure is None
    if fault == "truncate":
        path.write_bytes(b"")
    elif fault == "truncate_unread":
        with path.open("r+b") as stream:
            stream.truncate(200)  # Above cursor, below the previously observed file size.
    elif fault == "replace":
        replacement = tmp_path / "replacement"
        replacement.write_bytes(path.read_bytes())
        replacement.replace(path)
    else:
        with path.open("r+b") as stream:
            stream.seek(batch.read_offset_bytes - 1)
            stream.write(b"!")
    failure = reader.read(observed_monotonic_ns=1001).failure
    assert failure.code == {"truncate": "trace_truncated", "replace": "trace_replaced",
                            "rewrite": "trace_rewritten", "truncate_unread": "trace_truncated"}[fault]
    assert reader.read(observed_monotonic_ns=1002).failure is failure


def test_backlog_respects_byte_and_total_event_bounds_without_reparsing(tmp_path):
    path = tmp_path / "trace.jsonl"
    expected = [dict(event="unselected", index=index) for index in range(100)]
    path.write_bytes(b"".join(encoded(event) for event in expected))
    reader = BoundedJsonlReader(path, max_read_bytes=256, max_events=3, max_record_bytes=128)
    found = []
    for index in range(200):
        batch = reader.read(observed_monotonic_ns=1000 + index)
        assert batch.failure is None
        assert batch.bytes_read <= 256 and len(batch.records) <= 3
        assert batch.buffered_bytes <= 384
        found.extend(batch.records)
        if batch.is_caught_up:
            break
        assert batch.unread_bytes > 0 or batch.buffered_bytes > 0
    assert found == expected
    assert batch.parsed_offset_bytes == path.stat().st_size


def test_missing_trace_fails_without_ever_claiming_caught_up(tmp_path):
    reader = BoundedJsonlReader(tmp_path / "missing")
    batch = reader.read(observed_monotonic_ns=1000)
    assert batch.failure.code == "trace_io_error" and not batch.is_caught_up


FROZEN_ROOT = Path(__file__).resolve().parents[1] / "evidence/renderer_capacity_nominal_20261210"


def replay_frozen(run):
    """Read retained evidence with the same bounded API; retain only summaries."""
    directory = FROZEN_ROOT / f"production_series_{run:02d}"
    metadata = json.loads((directory / "terminal_command_drain.json").read_text())
    monitor = SupervisorSessionMonitor(TerminalDrainSession(
        boot_id=metadata["boot_id"], supervisor_pid=metadata["supervisor_pid"],
        supervisor_epoch=metadata["supervisor_clock_epoch"],
        post_arm_monotonic_ns=metadata["requested_monotonic_ns"],
        command_cutoff_sim_ns=metadata["command_cutoff_sim_ns"],
        native_timeout_sim_ns=metadata["native_timeout_sim_ns"]))
    reader = BoundedJsonlReader(directory / "supervisor.jsonl")
    count = polls = bytes_read = max_buffered = max_poll_ns = 0
    started_ns, cpu_started_ns = perf_counter_ns(), process_time_ns()
    while True:
        poll_started_ns = perf_counter_ns()
        batch = reader.read(observed_monotonic_ns=monotonic_ns())
        if batch.failure is not None:
            raise AssertionError(batch.failure)
        # Replay observations use the source's logical clock domain, allowing a
        # retained trace to be tested after a host reboot. This is not live lag.
        observed_ns = max((event["monotonic_ns"] for event in batch.records),
                          default=metadata["confirmation_observed_ns"])
        for event in batch.records:
            monitor.observe(event, observed_monotonic_ns=observed_ns)
        max_poll_ns = max(max_poll_ns, perf_counter_ns() - poll_started_ns)
        count += len(batch.records)
        polls += 1
        bytes_read += batch.bytes_read
        max_buffered = max(max_buffered, batch.buffered_bytes)
        assert batch.bytes_read <= reader.max_read_bytes
        assert len(batch.records) <= reader.max_events
        assert batch.buffered_bytes <= reader.max_read_bytes + reader.max_record_bytes
        if batch.is_caught_up:
            break
        if not batch.records and batch.unread_bytes == 0:
            raise AssertionError("frozen trace has an incomplete final record")
    monitor.require_initial_evidence(observed_monotonic_ns=observed_ns)
    monitor.require_terminal_evidence(observed_monotonic_ns=observed_ns)
    return monitor, dict(run=run, state=monitor.state, records=count, polls=polls,
                         bytes_read_including_anchors=bytes_read, max_buffered_bytes=max_buffered,
                         elapsed_ms=(perf_counter_ns() - started_ns) / 1e6,
                         cpu_ms=(process_time_ns() - cpu_started_ns) / 1e6,
                         maximum_poll_ms=max_poll_ns / 1e6,
                         first_failure_code=monitor.failure.code if monitor.failure else None)


@pytest.mark.parametrize("run", [1, 2, 3, 4, 5])
def test_frozen_series_replay_preserves_outcomes_and_detects_early_loss(run):
    if not (FROZEN_ROOT / f"production_series_{run:02d}/supervisor.jsonl").exists():
        pytest.skip("optional retained production evidence not present")
    monitor, _ = replay_frozen(run)
    if run < 5:
        assert monitor.failure is None
        assert monitor.state == "expected_terminal_stop_observed"
    else:
        failure = monitor.failure
        assert failure.code == "unexpected_terminal_latch"
        assert failure.original_event["monotonic_ns"] == 21840465990367
        assert failure.original_event["simulation_time_ns"] == 113_780_000_000
        assert failure.original_event["clock_valid"] is False
        assert failure.details["following_loss_decision"]["sequence"] == 3524
        assert failure.details["downstream_source_age_ms"] == pytest.approx(354.117468)
        assert failure.details["reason"] == "downstream_stop"


if __name__ == "__main__":
    # Optional local throughput measurement over preserved files, not a runtime test.
    print(json.dumps([replay_frozen(run)[1] for run in range(1, 6)], indent=2))
