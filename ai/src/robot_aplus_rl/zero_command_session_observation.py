"""Observe an already explicitly armed zero-only fixture; never authorize it."""
from dataclasses import asdict
from time import monotonic_ns

from .supervisor_session_monitor import (
    BoundedJsonlReader, SupervisorSessionMonitor, TerminalDrainSession,
)


class SupervisorSessionObservationError(RuntimeError):
    def __init__(self, record):
        self.record = record
        failure = record["failure"]
        super().__init__(f"zero-only supervisor observation failed: {failure['code']}")


class ZeroCommandSessionObservation:
    """One bounded read per poll; coverage is separate from authorization evidence.

    File reads are outside the supervisor/watchdog processes. Work is bounded,
    but ordinary filesystem calls have no hard wall-time guarantee. This observer
    supplements the existing independent heartbeat; it cannot replace it.
    """

    def __init__(self, path, metadata, *, clock=monotonic_ns):
        self._clock = clock
        self._reader = BoundedJsonlReader(path)
        self._monitor = SupervisorSessionMonitor(TerminalDrainSession(
            boot_id=metadata["boot_id"], supervisor_pid=metadata["supervisor_pid"],
            supervisor_epoch=metadata["supervisor_clock_epoch"],
            post_arm_monotonic_ns=metadata["requested_monotonic_ns"],
            command_cutoff_sim_ns=metadata["command_cutoff_sim_ns"],
            native_timeout_sim_ns=metadata["native_timeout_sim_ns"],
        ))
        self._batch = None
        self._polls = 0
        self._records = 0

    @property
    def has_initial_evidence(self):
        return self._monitor.state == "active_session_evidence_observed"

    @property
    def has_readable_backlog(self):
        """Report pending input without treating file coverage as session evidence."""
        return self._batch is not None and self._batch.has_readable_backlog

    def snapshot(self):
        failure = self._reader.failure or self._monitor.failure
        return {
            "scope": "terminal_drain_zero_only_observation",
            "clock": "CLOCK_MONOTONIC", "state": self._monitor.state,
            "polls": self._polls, "records": self._records,
            "failure": asdict(failure) if failure is not None else None,
            "coverage": ({key: value for key, value in asdict(self._batch).items()
                          if key not in {"records", "failure"}}
                         if self._batch is not None else None),
            "authorizes_control": False,
        }

    def _require_no_failure(self):
        if self._reader.failure is not None or self._monitor.failure is not None:
            raise SupervisorSessionObservationError(self.snapshot())

    def poll(self):
        self._batch = self._reader.read(observed_monotonic_ns=self._clock())
        self._polls += 1
        # A writer may append while read() is in progress. Validate future time
        # against a timestamp AFTER reading, never the older poll-entry time.
        observed_ns = self._clock()
        for event in self._batch.records:
            self._monitor.observe(event, observed_monotonic_ns=observed_ns)
        self._records += len(self._batch.records)
        self._require_no_failure()

    def require_initial_evidence(self):
        self._monitor.require_initial_evidence(observed_monotonic_ns=self._clock())
        self._require_no_failure()

    def require_terminal_evidence(self):
        self._monitor.require_terminal_evidence(observed_monotonic_ns=self._clock())
        self._require_no_failure()


class ArmedZeroCommandSessionObservation:
    """Observe a plain explicitly armed zero-only window, without a terminal contract.

    This reader cannot authorize control. Polling is bounded and can lag an
    asynchronous writer; complete-trace review remains a separate final check.
    """

    def __init__(self, path, *, boot_id, supervisor_pid, epoch,
                 post_arm_monotonic_ns, clock=monotonic_ns):
        if (not isinstance(boot_id, str) or not boot_id
                or type(supervisor_pid) is not int or supervisor_pid <= 0
                or type(epoch) is not int or epoch < 0
                or type(post_arm_monotonic_ns) is not int or post_arm_monotonic_ns <= 0):
            raise ValueError("an identified explicit-arm boundary is required")
        self._reader = BoundedJsonlReader(path)
        self._clock = clock
        self._identity = (boot_id, supervisor_pid, epoch)
        self._boundary = post_arm_monotonic_ns
        self._last_stamp = None
        self._last_sequence = None
        self._has_initial_evidence = False
        self._failure = None
        self._batch = None
        self._polls = 0
        self._records = 0

    def snapshot(self):
        failure = (asdict(self._reader.failure) if self._reader.failure else self._failure)
        return {
            "scope": "plain_armed_zero_only_observation",
            "clock": "CLOCK_MONOTONIC",
            "state": ("failed" if failure else
                      "active_session_evidence_observed" if self._has_initial_evidence else
                      "awaiting_initial_evidence"),
            "polls": self._polls, "records": self._records, "failure": failure,
            "coverage": ({key: value for key, value in asdict(self._batch).items()
                          if key not in {"records", "failure"}}
                         if self._batch is not None else None),
            "authorizes_control": False,
        }

    def _fail(self, code, observed_ns, event=None):
        if self._failure is None:
            self._failure = {"code": code, "observed_monotonic_ns": observed_ns,
                             "original_event": event}

    def _observe(self, event, observed_ns):
        relevant = {"supervisor_decision", "supervisor_session_invalidated",
                    "arm_transition", "stop_request_detected", "supervisor_shutdown",
                    "scheduled_stop_latched", "scheduled_simulation_stop_latched",
                    "localization_monitor_fault_latched"}
        if event["event"] not in relevant or self._failure is not None:
            return
        boot, pid, epoch = self._identity
        stamp = event.get("monotonic_ns")
        if (event.get("clock") != "CLOCK_MONOTONIC"
                or event.get("boot_id") != boot or event.get("emitter_boot_id") != boot
                or type(event.get("pid")) is not int or event["pid"] != pid
                or type(event.get("emitter_pid")) is not int or event["emitter_pid"] != pid
                or type(stamp) is not int or stamp <= 0 or stamp > observed_ns):
            self._fail("trace_identity_or_time_invalid", observed_ns, event)
            return
        if stamp <= self._boundary:
            if self._last_stamp is not None:
                self._fail("regressive_event_time", observed_ns, event)
            return
        if self._last_stamp is not None and stamp <= self._last_stamp:
            self._fail("regressive_event_time", observed_ns, event)
            return
        self._last_stamp = stamp
        if event["event"] != "supervisor_decision":
            self._fail("unexpected_session_transition", observed_ns, event)
            return
        sequence = event.get("sequence")
        if (type(sequence) is not int or sequence <= 0
                or (self._last_sequence is not None and sequence != self._last_sequence + 1)):
            self._fail("decision_sequence_discontinuity", observed_ns, event)
        elif type(event.get("epoch")) is not int or event["epoch"] != epoch:
            self._fail("trace_epoch_mismatch", observed_ns, event)
        elif (event.get("has_arm_authorization") is not True
              or event.get("has_active_arm_session") is not True):
            self._fail("supervisor_session_lost", observed_ns, event)
        else:
            self._last_sequence = sequence
            self._has_initial_evidence = True

    def poll(self):
        self._batch = self._reader.read(observed_monotonic_ns=self._clock())
        self._polls += 1
        observed_ns = self._clock()
        for event in self._batch.records:
            self._observe(event, observed_ns)
        self._records += len(self._batch.records)
        if self._reader.failure or self._failure:
            raise SupervisorSessionObservationError(self.snapshot())

    def require_initial_evidence(self):
        if not self._has_initial_evidence:
            self._fail("missing_initial_session_evidence", self._clock())
        if self._reader.failure or self._failure:
            raise SupervisorSessionObservationError(self.snapshot())
