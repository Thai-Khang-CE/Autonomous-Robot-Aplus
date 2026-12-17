"""Bounded trace observation for terminal-drain zero-only qualification.

This module cannot authorize, arm or re-arm anything. A caught-up file cursor is
not proof that the asynchronous writer has emitted every supervisor event. No
wall-time freshness limit or end-to-end command correspondence is inferred.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import json
import math
import os
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class MonitorFailure:
    code: str
    observed_monotonic_ns: int
    original_event: dict[str, Any] | None = None
    details: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class TraceBatch:
    records: tuple[dict[str, Any], ...]
    bytes_read: int
    read_offset_bytes: int
    parsed_offset_bytes: int
    unread_bytes: int
    buffered_bytes: int
    has_partial_line: bool
    is_caught_up: bool
    failure: MonitorFailure | None
    has_readable_backlog: bool = False


def _positive_int(value: Any) -> bool:
    return type(value) is int and value > 0


def _nonnegative_int(value: Any) -> bool:
    return type(value) is int and value >= 0


def _finite_number(value: Any) -> bool:
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def _invalid_constant(value):
    raise ValueError(f"non-finite JSON constant: {value}")


class BoundedJsonlReader:
    """Consume newly appended complete UTF-8 records, with two hard work bounds.

    Each read() reads at most max_read_bytes bytes INCLUDING the continuity
    anchor, and decodes at most max_events complete records, selected or not.
    A record including its newline must fit max_record_bytes. Retained raw
    bytes are bounded by max_read_bytes + max_record_bytes; no history is kept.

    Inode changes, observed shrinkage, and changed 64-byte cursor anchors fail
    closed. An arbitrary same-inode rewrite between polls that restores that
    anchor cannot be proven absent without an append-only filesystem protocol.
    The producer must retain the existing append-only trace contract.
    """

    def __init__(self, path: str | Path, *, max_read_bytes: int = 65_536,
                 max_events: int = 128, max_record_bytes: int = 8_192):
        if (not _positive_int(max_read_bytes) or max_read_bytes <= 64
                or not _positive_int(max_events) or not _positive_int(max_record_bytes)):
            raise ValueError("positive reader bounds required; byte budget must exceed 64")
        self.path = Path(path)
        self.max_read_bytes = max_read_bytes
        self.max_events = max_events
        self.max_record_bytes = max_record_bytes
        self.failure: MonitorFailure | None = None
        self._identity: tuple[int, int] | None = None
        self._offset = 0
        self._size = 0
        self._buffer = b""
        self._anchor = b""
        self._line_count = 0

    def _fail(self, code, observed_ns, **details):
        if self.failure is None:
            self.failure = MonitorFailure(code, observed_ns, details=details)

    def _decode(self, records, observed_ns):
        consumed = 0
        while len(records) < self.max_events:
            end = self._buffer.find(b"\n", consumed)
            if end < 0:
                if len(self._buffer) - consumed >= self.max_record_bytes:
                    self._fail("record_too_large", observed_ns, line=self._line_count + 1)
                break
            raw = self._buffer[consumed:end + 1]
            if len(raw) > self.max_record_bytes:
                self._fail("record_too_large", observed_ns, line=self._line_count + 1)
                break
            try:
                record = json.loads(raw.decode("utf-8"), object_pairs_hook=_unique_object,
                                    parse_constant=_invalid_constant)
                if not isinstance(record, dict) or not isinstance(record.get("event"), str):
                    raise ValueError("record must be an object with an event name")
                if not record["event"]:
                    raise ValueError("empty event name")
            except (UnicodeError, ValueError, RecursionError) as error:
                self._fail("malformed_record", observed_ns, line=self._line_count + 1,
                           byte_offset=self._offset - len(self._buffer) + consumed,
                           error=str(error), raw_prefix=raw[:256].decode("utf-8", errors="replace"))
                break
            records.append(record)
            self._line_count += 1
            consumed = end + 1
        self._buffer = self._buffer[consumed:]

    def read(self, *, observed_monotonic_ns: int) -> TraceBatch:
        """Return bounded records plus explicit file coverage; failures are sticky."""
        if not _positive_int(observed_monotonic_ns):
            raise ValueError("observed time must be positive CLOCK_MONOTONIC nanoseconds")
        records: list[dict[str, Any]] = []
        bytes_read = 0
        if self.failure is None:
            try:
                with self.path.open("rb", buffering=0) as stream:
                    stat = os.fstat(stream.fileno())
                    identity = (stat.st_dev, stat.st_ino)
                    if self._identity is None:
                        self._identity = identity
                    if identity != self._identity:
                        self._fail("trace_replaced", observed_monotonic_ns)
                    elif stat.st_size < max(self._offset, self._size):
                        self._fail("trace_truncated", observed_monotonic_ns,
                                   read_offset_bytes=self._offset, size=stat.st_size)
                    else:
                        self._size = stat.st_size
                        if self._anchor:
                            stream.seek(self._offset - len(self._anchor))
                            anchor = stream.read(len(self._anchor))
                            bytes_read += len(anchor)
                            if anchor != self._anchor:
                                self._fail("trace_rewritten", observed_monotonic_ns)
                        if self.failure is None:
                            self._decode(records, observed_monotonic_ns)
                        if self.failure is None and len(records) < self.max_events:
                            stream.seek(self._offset)
                            data = stream.read(self.max_read_bytes - bytes_read)
                            bytes_read += len(data)
                            self._offset += len(data)
                            self._anchor = (self._anchor + data)[-64:]
                            self._buffer += data
                            self._decode(records, observed_monotonic_ns)
                        end = os.fstat(stream.fileno())
                        self._size = end.st_size
                        if self._size < self._offset:
                            self._fail("trace_truncated", observed_monotonic_ns)
                        path_stat = self.path.stat()
                        if (path_stat.st_dev, path_stat.st_ino) != self._identity:
                            self._fail("trace_replaced", observed_monotonic_ns)
            except OSError as error:
                self._fail("trace_io_error", observed_monotonic_ns, error=str(error))
        unread = max(0, self._size - self._offset)
        return TraceBatch(tuple(records), bytes_read, self._offset,
                          self._offset - len(self._buffer), unread, len(self._buffer),
                          bool(self._buffer) and not self._buffer.endswith(b"\n"),
                          self.failure is None and unread == 0 and not self._buffer,
                          self.failure, unread > 0 or b"\n" in self._buffer)


@dataclass(frozen=True)
class TerminalDrainSession:
    boot_id: str
    supervisor_pid: int
    supervisor_epoch: int
    post_arm_monotonic_ns: int
    command_cutoff_sim_ns: int
    native_timeout_sim_ns: int
    scope: str = "terminal_drain_zero_only"

    def __post_init__(self):
        if (self.scope != "terminal_drain_zero_only" or not isinstance(self.boot_id, str)
                or not self.boot_id or not _positive_int(self.supervisor_pid)
                or not _nonnegative_int(self.supervisor_epoch)
                or not _positive_int(self.post_arm_monotonic_ns)
                or not _positive_int(self.command_cutoff_sim_ns)
                or not _positive_int(self.native_timeout_sim_ns)
                or self.command_cutoff_sim_ns >= self.native_timeout_sim_ns):
            raise ValueError("a source-identified post-arm zero-only terminal contract is required")


_TRANSITIONS = frozenset(("scheduled_simulation_stop_accepted", "terminal_cutoff_confirmed",
                          "scheduled_simulation_stop_latched"))
_RELEVANT = _TRANSITIONS | frozenset(("supervisor_decision", "supervisor_session_invalidated",
                                     "arm_transition", "stop_request_detected",
                                     "supervisor_shutdown", "scheduled_stop_latched"))


class SupervisorSessionMonitor:
    """Pure session evidence validation; retained state is constant-sized.

    post_arm_monotonic_ns is an explicit trusted lower boundary AFTER successful
    arming (e.g. the terminal-drain request timestamp). Read from file offset zero
    to retain all later decisions and the accepted/confirmed transitions. Earlier
    records cannot establish authorization. Initial evidence must be explicitly
    required by the harness before its active window; missing data stays pending.

    Only supervisor_decision owns the tick sequence. Transitions have no sequence
    in the existing schema: singleton/order checks apply instead. Other streams,
    including downstream_status with native legacy pid/boot fields, are ignored.
    """

    def __init__(self, session: TerminalDrainSession):
        self.session = session
        self.failure: MonitorFailure | None = None
        self.has_initial_authorization_evidence = False
        self.last_decision_monotonic_ns: int | None = None
        self.last_relevant_monotonic_ns: int | None = None
        self._last_sequence: int | None = None
        self._accepted_ns: int | None = None
        self._confirmed_ns: int | None = None
        self._terminal_ns: int | None = None

    @property
    def state(self) -> str:
        if self.failure is not None:
            return "failed"
        if self._terminal_ns is not None:
            return "expected_terminal_stop_observed"
        if (self.has_initial_authorization_evidence and self._accepted_ns is not None
                and self._confirmed_ns is not None):
            return "active_session_evidence_observed"
        return "awaiting_initial_evidence"

    def decision_age_ns(self, *, observed_monotonic_ns: int) -> int | None:
        """Age of the last validated decision; not a delivery/freshness bound.

        None means no post-arm decision has been validated. After failure the
        validation cursor freezes. Combine this separately
        with TraceBatch's unread/partial coverage, never with an inferred permit.
        """
        if (not _positive_int(observed_monotonic_ns)
                or (self.last_decision_monotonic_ns is not None
                    and observed_monotonic_ns < self.last_decision_monotonic_ns)):
            raise ValueError("observation must not precede the parsed decision")
        if self.last_decision_monotonic_ns is None:
            return None
        return observed_monotonic_ns - self.last_decision_monotonic_ns

    def _fail(self, code, observed_ns, event=None, **details):
        if self.failure is None:
            self.failure = MonitorFailure(code, observed_ns,
                                          dict(event) if event is not None else None, details)

    @staticmethod
    def _decision_context(event):
        context = {"reason": event.get("reason"), "sequence": event.get("sequence"),
                   "evaluated_at": event.get("evaluated_at"),
                   "downstream_source_at": event.get("downstream_source_at")}
        if (_finite_number(event.get("evaluated_at"))
                and _finite_number(event.get("downstream_source_at"))):
            context["downstream_source_age_ms"] = (
                event["evaluated_at"] - event["downstream_source_at"]) * 1000
        return context

    def observe(self, event: dict[str, Any], *, observed_monotonic_ns: int) -> None:
        """Observe one parsed row; never return a live authorization decision."""
        if not _positive_int(observed_monotonic_ns):
            raise ValueError("observed time must be positive CLOCK_MONOTONIC nanoseconds")
        if (not isinstance(event, dict) or not isinstance(event.get("event"), str)
                or not event["event"]):
            self._fail("malformed_event", observed_monotonic_ns)
            return
        name = event["event"]
        if name not in _RELEVANT:
            return
        expected = self.session
        stamp = event.get("monotonic_ns")
        if (event.get("clock") != "CLOCK_MONOTONIC"
                or event.get("emitter_boot_id") != expected.boot_id
                or event.get("boot_id") != expected.boot_id
                or type(event.get("emitter_pid")) is not int
                or event["emitter_pid"] != expected.supervisor_pid
                or type(event.get("pid")) is not int or event["pid"] != expected.supervisor_pid):
            self._fail("trace_identity_mismatch", observed_monotonic_ns, event)
            return
        if not _positive_int(stamp) or stamp > observed_monotonic_ns:
            self._fail("invalid_trace_time", observed_monotonic_ns, event)
            return
        if stamp <= expected.post_arm_monotonic_ns:
            if self.last_relevant_monotonic_ns is not None:
                self._fail("regressive_event_time", observed_monotonic_ns, event)
            return
        if (name in _TRANSITIONS or name in ("supervisor_decision", "arm_transition",
                                             "supervisor_session_invalidated")):
            if (not _nonnegative_int(event.get("epoch"))
                    or event["epoch"] != expected.supervisor_epoch):
                self._fail("trace_epoch_mismatch", observed_monotonic_ns, event)
                return
        # A legacy latch is emitted before its loss decision. Preserve the first
        # failure, adding only one subsequent source-identified loss observation.
        if self.failure is not None:
            if (self.failure.code == "unexpected_terminal_latch"
                    and "following_loss_decision" not in self.failure.details
                    and name == "supervisor_decision"
                    and stamp >= self.failure.original_event["monotonic_ns"]
                    and _positive_int(event.get("sequence"))
                    and event["sequence"] == self._last_sequence + 1
                    and type(event.get("has_arm_authorization")) is bool
                    and type(event.get("has_active_arm_session")) is bool
                    and (event.get("has_arm_authorization") is False
                         or event.get("has_active_arm_session") is False)):
                details = dict(self.failure.details)
                details["following_loss_decision"] = dict(event)
                details["following_loss_observed_monotonic_ns"] = observed_monotonic_ns
                details.update(self._decision_context(event))
                self.failure = replace(self.failure, details=details)
            return
        if self.last_relevant_monotonic_ns is not None and stamp <= self.last_relevant_monotonic_ns:
            self._fail("regressive_event_time", observed_monotonic_ns, event)
            return
        self.last_relevant_monotonic_ns = stamp
        if name == "supervisor_decision":
            sequence = event.get("sequence")
            if (not _positive_int(sequence) or (self._last_sequence is not None
                                               and sequence != self._last_sequence + 1)):
                self._fail("decision_sequence_discontinuity", observed_monotonic_ns, event,
                           prior_sequence=self._last_sequence)
                return
            self._last_sequence = sequence
            self.last_decision_monotonic_ns = stamp
            if (type(event.get("has_arm_authorization")) is not bool
                    or type(event.get("has_active_arm_session")) is not bool
                    or not _finite_number(event.get("sim_time")) or event["sim_time"] < 0):
                self._fail("malformed_decision", observed_monotonic_ns, event)
            elif self._terminal_ns is None:
                if not event["has_arm_authorization"] or not event["has_active_arm_session"]:
                    self._fail("supervisor_session_lost", observed_monotonic_ns, event,
                               **self._decision_context(event))
                elif (not self.has_initial_authorization_evidence
                      and event["sim_time"] >= self.session.command_cutoff_sim_ns / 1e9):
                    self._fail("initial_authorization_outside_active_window",
                               observed_monotonic_ns, event)
                else:
                    self.has_initial_authorization_evidence = True
            elif event["has_arm_authorization"]:
                self._fail("authorization_after_terminal_stop", observed_monotonic_ns, event)
        elif name in _TRANSITIONS:
            sim_ns = event.get("simulation_time_ns")
            if (type(event.get("simulation_deadline_ns")) is not int
                    or event["simulation_deadline_ns"] != expected.command_cutoff_sim_ns
                    or not _nonnegative_int(sim_ns)):
                self._fail("invalid_terminal_transition", observed_monotonic_ns, event)
            elif name == "scheduled_simulation_stop_accepted":
                if self._accepted_ns is not None or sim_ns >= expected.command_cutoff_sim_ns:
                    self._fail("invalid_cutoff_acceptance", observed_monotonic_ns, event)
                else:
                    self._accepted_ns = stamp
            elif name == "terminal_cutoff_confirmed":
                if (self._accepted_ns is None or self._confirmed_ns is not None
                        or sim_ns >= expected.command_cutoff_sim_ns):
                    self._fail("invalid_cutoff_confirmation", observed_monotonic_ns, event)
                else:
                    self._confirmed_ns = stamp
            elif (self._terminal_ns is not None or self._confirmed_ns is None
                  or not self.has_initial_authorization_evidence):
                self._fail("missing_or_duplicate_terminal_evidence", observed_monotonic_ns, event)
            elif (event.get("clock_valid") is not True
                  or not expected.command_cutoff_sim_ns <= sim_ns < expected.native_timeout_sim_ns):
                self._fail("unexpected_terminal_latch", observed_monotonic_ns, event,
                           cutoff_sim_ns=expected.command_cutoff_sim_ns,
                           native_timeout_sim_ns=expected.native_timeout_sim_ns)
            else:
                self._terminal_ns = stamp
        elif name == "supervisor_session_invalidated":
            if (not _nonnegative_int(event.get("arm_clock_epoch"))
                    or event["arm_clock_epoch"] != expected.supervisor_epoch):
                self._fail("trace_epoch_mismatch", observed_monotonic_ns, event)
            elif self._terminal_ns is None:
                self._fail("supervisor_session_invalidated", observed_monotonic_ns, event,
                           **self._decision_context(event))
        elif name == "arm_transition" or name == "scheduled_stop_latched":
            self._fail("unexpected_session_transition", observed_monotonic_ns, event)
        elif self._terminal_ns is None:
            self._fail("supervisor_stopped_before_cutoff", observed_monotonic_ns, event)

    def require_initial_evidence(self, *, observed_monotonic_ns: int) -> None:
        """Explicit active-window gate after bounded startup catch-up; no new timeout."""
        if not _positive_int(observed_monotonic_ns):
            raise ValueError("observed time must be positive CLOCK_MONOTONIC nanoseconds")
        if self.state == "awaiting_initial_evidence":
            self._fail("missing_initial_session_evidence", observed_monotonic_ns,
                       has_authorization_evidence=self.has_initial_authorization_evidence,
                       has_cutoff_acceptance=self._accepted_ns is not None,
                       has_cutoff_confirmation=self._confirmed_ns is not None)

    def require_terminal_evidence(self, *, observed_monotonic_ns: int) -> None:
        """End-of-qualification coverage check; this is not the full drain proof."""
        if not _positive_int(observed_monotonic_ns):
            raise ValueError("observed time must be positive CLOCK_MONOTONIC nanoseconds")
        if self._terminal_ns is None:
            self._fail("missing_terminal_session_evidence", observed_monotonic_ns)
