"""Optional, non-authoritative timing for Gazebo clock topology queries."""
from __future__ import annotations

import json
import os
from pathlib import Path
from threading import get_native_id
from time import monotonic_ns, thread_time_ns
from typing import Callable


def _namespace_ids(path: Path) -> dict[str, list[int]]:
    try:
        values = {}
        for line in path.read_text(encoding="ascii").splitlines():
            name, separator, raw = line.partition(":")
            if separator and name in {"NStgid", "NSpid"}:
                values[name] = [int(value) for value in raw.split()]
        return values
    except Exception:
        return {}


def _process_specific_trace_path(environment_name: str) -> str | None:
    output = os.environ.get(environment_name)
    return output.replace("{pid}", str(os.getpid())) if output else None


def current_thread_schedstat(tid: int | None = None) -> tuple[int, int, int] | None:
    """Return Linux runtime, run-queue wait, and timeslice counters for this thread."""
    native_tid = get_native_id() if tid is None else tid
    try:
        values = Path(f"/proc/self/task/{native_tid}/schedstat").read_text(
            encoding="ascii"
        ).split()
        if len(values) < 3:
            return None
        return tuple(int(value) for value in values[:3])
    except (OSError, ValueError):
        return None


class GazeboTopologyParentReadTrace:
    """Optional timing of the worker's receipt and parsing of probe stdout."""

    def __init__(self, output: str | None) -> None:
        self._stream = None
        self._sequence = 0
        if not output:
            return
        try:
            path = Path(output)
            path.parent.mkdir(parents=True, exist_ok=True)
            self._stream = path.open("x", encoding="utf-8", buffering=1)
            self._boot_id = Path("/proc/sys/kernel/random/boot_id").read_text(
                encoding="ascii"
            ).strip()
            self._pid = os.getpid()
            self._tid = get_native_id()
            self._process_namespace_ids = _namespace_ids(Path("/proc/self/status"))
            self._thread_namespace_ids = _namespace_ids(
                Path(f"/proc/self/task/{self._tid}/status")
            )
        except Exception:
            self.close()

    @classmethod
    def from_environment(cls) -> "GazeboTopologyParentReadTrace":
        return cls(_process_specific_trace_path(
            "ROBOT_APLUS_GZ_TOPOLOGY_PARENT_TRACE_PATH"
        ))

    @property
    def enabled(self) -> bool:
        return self._stream is not None

    def record(
        self,
        *,
        probe_sequence: int,
        read_started_monotonic_ns: int,
        line_received_monotonic_ns: int,
        read_started_thread_cpu_ns: int,
        line_received_thread_cpu_ns: int,
        schedstat_before: tuple[int, int, int] | None,
        schedstat_after: tuple[int, int, int] | None,
        parse_outcome: str,
        child_checked_at_monotonic_s: float | None = None,
        publisher_count: int | None = None,
        state_applied_monotonic_ns: int | None = None,
    ) -> None:
        if self._stream is None:
            return
        schedstat_delta = None
        if schedstat_before is not None and schedstat_after is not None:
            schedstat_delta = {
                "runtime_ns": schedstat_after[0] - schedstat_before[0],
                "runqueue_wait_ns": schedstat_after[1] - schedstat_before[1],
                "timeslices": schedstat_after[2] - schedstat_before[2],
            }
        self._sequence += 1
        record = {
            "schema": 1,
            "event": "parent_stdout_read",
            "probe_sequence": probe_sequence,
            "clock": "CLOCK_MONOTONIC",
            "boot_id": self._boot_id,
            "pid": self._pid,
            "tid": self._tid,
            "pid_namespace_ids": self._process_namespace_ids,
            "thread_namespace_ids": self._thread_namespace_ids,
            "read_started_monotonic_ns": read_started_monotonic_ns,
            "line_received_monotonic_ns": line_received_monotonic_ns,
            "elapsed_wall_ns": line_received_monotonic_ns - read_started_monotonic_ns,
            "read_started_thread_cpu_ns": read_started_thread_cpu_ns,
            "line_received_thread_cpu_ns": line_received_thread_cpu_ns,
            "elapsed_thread_cpu_ns": (
                line_received_thread_cpu_ns - read_started_thread_cpu_ns
            ),
            "schedstat_before": schedstat_before,
            "schedstat_after": schedstat_after,
            "schedstat_delta": schedstat_delta,
            "child_checked_at_monotonic_s": child_checked_at_monotonic_s,
            "publisher_count": publisher_count,
            "parse_outcome": parse_outcome,
            "state_applied_monotonic_ns": state_applied_monotonic_ns,
        }
        try:
            self._stream.write(json.dumps(record, separators=(",", ":")) + "\n")
            self._stream.flush()
        except Exception:
            self.close()

    def close(self) -> None:
        stream = self._stream
        self._stream = None
        if stream is not None:
            try:
                stream.close()
            except Exception:
                pass


class GazeboTopologyQueryTrace:
    """Measure the isolated topology probe without changing its fail-closed result."""

    def __init__(self, output: str | None) -> None:
        self._stream = None
        self._sequence = 0
        if not output:
            return
        try:
            path = Path(output)
            path.parent.mkdir(parents=True, exist_ok=True)
            boot_id = Path("/proc/sys/kernel/random/boot_id").read_text(
                encoding="ascii"
            ).strip()
            self._stream = path.open("x", encoding="utf-8", buffering=1)
            self._boot_id = boot_id
            self._pid = os.getpid()
            self._tid = get_native_id()
            self._process_namespace_ids = _namespace_ids(Path("/proc/self/status"))
            self._thread_namespace_ids = _namespace_ids(
                Path(f"/proc/self/task/{self._tid}/status")
            )
        except Exception:
            self.close()

    @classmethod
    def from_environment(cls) -> "GazeboTopologyQueryTrace":
        return cls(_process_specific_trace_path("ROBOT_APLUS_GZ_TOPOLOGY_TRACE_PATH"))

    @property
    def enabled(self) -> bool:
        return self._stream is not None

    def query(
        self, topic: str, sequence: int, operation: Callable[[], int],
    ) -> int:
        if self._stream is None:
            try:
                return operation()
            except Exception:
                return 0

        trace_started_wall_ns = monotonic_ns()
        trace_started_cpu_ns = thread_time_ns()
        self._write({
            "schema": 1,
            "event": "query_start",
            "topic": topic,
            "probe_sequence": sequence,
            "clock": "CLOCK_MONOTONIC",
            "boot_id": self._boot_id,
            "pid": self._pid,
            "tid": self._tid,
            "pid_namespace_ids": self._process_namespace_ids,
            "thread_namespace_ids": self._thread_namespace_ids,
            "trace_started_monotonic_ns": trace_started_wall_ns,
            "trace_started_thread_cpu_ns": trace_started_cpu_ns,
            "note": "Flushed immediately before operation; unmatched start is not an exact call-entry timestamp.",
        })
        operation_started_wall_ns = monotonic_ns()
        operation_started_cpu_ns = thread_time_ns()
        schedstat_before = current_thread_schedstat()
        try:
            publisher_count = operation()
        except Exception as error:
            completed_cpu_ns = thread_time_ns()
            completed_wall_ns = monotonic_ns()
            schedstat_after = current_thread_schedstat()
            self._write({
                "schema": 1,
                "event": "query_complete",
                "topic": topic,
                "probe_sequence": sequence,
                "clock": "CLOCK_MONOTONIC",
                "boot_id": self._boot_id,
                "pid": self._pid,
                "tid": self._tid,
                "pid_namespace_ids": self._process_namespace_ids,
                "thread_namespace_ids": self._thread_namespace_ids,
                "operation_started_monotonic_ns": operation_started_wall_ns,
                "completed_monotonic_ns": completed_wall_ns,
                "elapsed_wall_ns": completed_wall_ns - operation_started_wall_ns,
                "elapsed_thread_cpu_ns": completed_cpu_ns - operation_started_cpu_ns,
                "schedstat_before": schedstat_before,
                "schedstat_after": schedstat_after,
                "schedstat_delta": self._schedstat_delta(
                    schedstat_before, schedstat_after
                ),
                "pre_query_trace_wall_ns": operation_started_wall_ns - trace_started_wall_ns,
                "pre_query_trace_thread_cpu_ns": operation_started_cpu_ns - trace_started_cpu_ns,
                "outcome": "exception",
                "exception_type": type(error).__name__,
                "exception_message": str(error)[:512],
            })
            return 0

        completed_cpu_ns = thread_time_ns()
        completed_wall_ns = monotonic_ns()
        schedstat_after = current_thread_schedstat()
        self._write({
            "schema": 1,
            "event": "query_complete",
            "topic": topic,
            "probe_sequence": sequence,
            "clock": "CLOCK_MONOTONIC",
            "boot_id": self._boot_id,
            "pid": self._pid,
            "tid": self._tid,
            "pid_namespace_ids": self._process_namespace_ids,
            "thread_namespace_ids": self._thread_namespace_ids,
            "operation_started_monotonic_ns": operation_started_wall_ns,
            "completed_monotonic_ns": completed_wall_ns,
            "elapsed_wall_ns": completed_wall_ns - operation_started_wall_ns,
            "elapsed_thread_cpu_ns": completed_cpu_ns - operation_started_cpu_ns,
            "schedstat_before": schedstat_before,
            "schedstat_after": schedstat_after,
            "schedstat_delta": self._schedstat_delta(
                schedstat_before, schedstat_after
            ),
            "pre_query_trace_wall_ns": operation_started_wall_ns - trace_started_wall_ns,
            "pre_query_trace_thread_cpu_ns": operation_started_cpu_ns - trace_started_cpu_ns,
            "outcome": "ok",
            "publisher_count": publisher_count,
        })
        return publisher_count

    @staticmethod
    def _schedstat_delta(
        before: tuple[int, int, int] | None,
        after: tuple[int, int, int] | None,
    ) -> dict[str, int] | None:
        if before is None or after is None:
            return None
        return {
            "runtime_ns": after[0] - before[0],
            "runqueue_wait_ns": after[1] - before[1],
            "timeslices": after[2] - before[2],
        }

    def _write(self, record: dict) -> None:
        if self._stream is None:
            return
        self._sequence += 1
        record["trace_sequence"] = self._sequence
        try:
            self._stream.write(json.dumps(record, separators=(",", ":")) + "\n")
            self._stream.flush()
        except Exception:
            self.close()

    def close(self) -> None:
        stream = self._stream
        self._stream = None
        if stream is not None:
            try:
                stream.close()
            except Exception:
                pass
