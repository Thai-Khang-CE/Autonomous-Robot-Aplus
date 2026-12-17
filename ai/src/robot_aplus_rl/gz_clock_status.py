"""Validated CLOCK_MONOTONIC status records from the isolated Gazebo clock monitor."""

import json
from threading import Lock
from time import monotonic_ns

MAX_CLOCK_STATUS_AGE_NS = 300_000_000
CLOCK_TYPE = "CLOCK_MONOTONIC"


class ClockEpochMonitor:
    """Track Gazebo clock epochs from a non-ROS control process."""

    def __init__(self, boot_id: str, pid: int) -> None:
        self._boot_id = boot_id
        self._pid = pid
        self._lock = Lock()
        self._sequence = 0
        self._epoch = 0
        self._last_sim_ns = None
        self._invalid_latched = False
        self._epoch_transition = None
        self._latest = None

    def receive(self, sec, nsec, received_ns: int | None = None) -> None:
        if received_ns is None:
            received_ns = monotonic_ns()
        valid = (
            type(sec) is int and type(nsec) is int and sec >= 0
            and 0 <= nsec < 1_000_000_000
        )
        sim_ns = sec * 1_000_000_000 + nsec if valid else None
        with self._lock:
            self._sequence += 1
            if not valid:
                if not self._invalid_latched:
                    self._epoch += 1
                    self._epoch_transition = {
                        "sequence": self._sequence,
                        "epoch": self._epoch,
                        "reason": "invalid_timestamp",
                        "previous_sim_time_ns": self._last_sim_ns,
                        "observed_sim_time_ns": None,
                    }
                self._invalid_latched = True
            else:
                if self._invalid_latched:
                    self._invalid_latched = False
                elif self._last_sim_ns is not None and sim_ns < self._last_sim_ns:
                    self._epoch += 1
                    self._epoch_transition = {
                        "sequence": self._sequence,
                        "epoch": self._epoch,
                        "reason": "backward_sample",
                        "previous_sim_time_ns": self._last_sim_ns,
                        "observed_sim_time_ns": sim_ns,
                    }
                self._last_sim_ns = sim_ns
            self._latest = {
                "schema": 1,
                "clock_type": CLOCK_TYPE,
                "boot_id": self._boot_id,
                "pid": self._pid,
                "sequence": self._sequence,
                "epoch": self._epoch,
                "received_monotonic_ns": received_ns,
                "valid": valid,
                "sim_time_ns": sim_ns,
                "epoch_transition": (dict(self._epoch_transition)
                                     if self._epoch_transition is not None else None),
            }

    def snapshot(self) -> dict | None:
        with self._lock:
            if self._latest is None:
                return None
            return dict(self._latest)


def parse_clock_status_line(
    line: str,
    *,
    expected_boot_id: str,
    expected_pid: int,
    previous_sequence: int,
    previous_epoch: int,
    now_ns: int,
    require_fresh: bool = True,
) -> dict:
    """Validate one monitor record before it can affect supervisor readiness."""
    try:
        row = json.loads(line)
    except (json.JSONDecodeError, TypeError) as error:
        raise ValueError("invalid Gazebo clock monitor JSON") from error
    if not isinstance(row, dict) or type(row.get("schema")) is not int or row["schema"] != 1:
        raise ValueError("unsupported Gazebo clock monitor schema")
    if type(expected_boot_id) is not str or not expected_boot_id:
        raise ValueError("expected WSL boot identity is unavailable")
    if type(expected_pid) is not int or expected_pid <= 0:
        raise ValueError("expected clock monitor process identity is invalid")
    if type(now_ns) is not int or now_ns <= 0:
        raise ValueError("receiver monotonic timestamp is invalid")
    if type(require_fresh) is not bool:
        raise ValueError("freshness requirement must be a boolean")
    if row.get("clock_type") != CLOCK_TYPE:
        raise ValueError("Gazebo clock monitor used an incompatible clock")
    if row.get("boot_id") != expected_boot_id:
        raise ValueError("Gazebo clock monitor boot ID mismatch")
    if type(row.get("pid")) is not int or row["pid"] != expected_pid:
        raise ValueError("Gazebo clock monitor process identity mismatch")
    for field in ("sequence", "epoch", "received_monotonic_ns", "emitted_monotonic_ns"):
        if type(row.get(field)) is not int or row[field] < 0:
            raise ValueError(f"invalid Gazebo clock monitor {field}")
    if type(row.get("valid")) is not bool:
        raise ValueError("invalid Gazebo clock monitor validity flag")
    sim_ns = row.get("sim_time_ns")
    if row["valid"]:
        if type(sim_ns) is not int or sim_ns < 0:
            raise ValueError("invalid Gazebo simulation timestamp")
    elif sim_ns is not None:
        raise ValueError("invalid Gazebo timestamp must not carry simulation time")
    transition = row.get("epoch_transition")
    if transition is not None:
        if not isinstance(transition, dict):
            raise ValueError("invalid Gazebo epoch transition metadata")
        if transition.get("reason") not in {"invalid_timestamp", "backward_sample"}:
            raise ValueError("invalid Gazebo epoch transition reason")
        for field in ("sequence", "epoch"):
            if type(transition.get(field)) is not int or transition[field] <= 0:
                raise ValueError(f"invalid Gazebo epoch transition {field}")
        if transition["sequence"] > row["sequence"] or transition["epoch"] > row["epoch"]:
            raise ValueError("Gazebo epoch transition is newer than its status row")
        previous_sim_ns = transition.get("previous_sim_time_ns")
        observed_sim_ns = transition.get("observed_sim_time_ns")
        if previous_sim_ns is not None and (
            type(previous_sim_ns) is not int or previous_sim_ns < 0
        ):
            raise ValueError("invalid previous Gazebo transition timestamp")
        if observed_sim_ns is not None and (
            type(observed_sim_ns) is not int or observed_sim_ns < 0
        ):
            raise ValueError("invalid observed Gazebo transition timestamp")
        if transition["reason"] == "invalid_timestamp" and observed_sim_ns is not None:
            raise ValueError("invalid timestamp transition must not carry observed time")
        if transition["reason"] == "backward_sample" and (
            previous_sim_ns is None or observed_sim_ns is None
            or observed_sim_ns >= previous_sim_ns
        ):
            raise ValueError("backward transition timestamps are inconsistent")
    if row["sequence"] <= previous_sequence:
        raise ValueError("Gazebo clock monitor sequence did not advance")
    if row["epoch"] < previous_epoch:
        raise ValueError("Gazebo clock monitor epoch moved backwards")
    received_ns = row["received_monotonic_ns"]
    emitted_ns = row["emitted_monotonic_ns"]
    if not (0 < received_ns <= emitted_ns <= now_ns):
        raise ValueError("Gazebo clock monitor timestamp order is invalid")
    if require_fresh and now_ns - received_ns > MAX_CLOCK_STATUS_AGE_NS:
        raise ValueError("Gazebo clock monitor sample is stale")
    return row
