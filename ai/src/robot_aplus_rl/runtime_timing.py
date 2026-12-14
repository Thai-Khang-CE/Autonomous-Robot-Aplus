"""Optional memory-only phase/GC timing for supervised simulation diagnostics.

Collection settings are never changed. Records export after shutdown, so abrupt
termination can lose the buffer; downstream safety and command traces are separate.
"""
from __future__ import annotations

from collections import deque
import gc
import json
import os
from pathlib import Path
import threading
from time import monotonic_ns, thread_time_ns


class RuntimeTimingRecorder:
    def __init__(self, output: Path, *, capacity: int = 16384) -> None:
        if type(capacity) is not int or capacity <= 0:
            raise ValueError("timing capacity must be a positive integer")
        self.output = output
        self.boot_id = Path("/proc/sys/kernel/random/boot_id").read_text(encoding="utf-8").strip()
        self.pid = os.getpid()
        self._records = deque(maxlen=capacity)
        self._operation_summaries = {}
        self._gc_records = deque(maxlen=2048)
        self._active_gc = {}
        self._record_count = 0
        self._gc_count = 0
        self._is_closed = False
        self.metadata = {}
        gc.callbacks.append(self._gc_callback)

    @classmethod
    def from_environment(cls):
        value = os.environ.get("ROBOT_APLUS_SUPERVISOR_TIMING_PATH")
        return cls(Path(value)) if value else None

    def measure(self, operation_name, operation, *args, **kwargs):
        started = monotonic_ns()
        cpu_started = thread_time_ns()
        is_succeeded = False
        try:
            result = operation(*args, **kwargs)
            is_succeeded = True
            return result
        finally:
            cpu_finished = thread_time_ns()
            completed = monotonic_ns()
            self._record_operation(
                operation_name, started, completed, cpu_started, cpu_finished, is_succeeded,
            )

    async def measure_async(self, operation_name, operation, *args, **kwargs):
        started = monotonic_ns()
        cpu_started = thread_time_ns()
        is_succeeded = False
        try:
            result = await operation(*args, **kwargs)
            is_succeeded = True
            return result
        finally:
            cpu_finished = thread_time_ns()
            completed = monotonic_ns()
            self._record_operation(
                operation_name, started, completed, cpu_started, cpu_finished, is_succeeded,
            )

    def _record_operation(self, name, started, completed, cpu_started, cpu_finished, succeeded):
        tid = threading.get_native_id()
        self._record_count += 1
        row = (
            self._record_count, name, tid, started, completed,
            cpu_started, cpu_finished, succeeded,
        )
        self._records.append(row)
        # One writer per native thread/operation key. Retain whole-window extrema
        # independently of the recent ring; nested scopes still overlap.
        key = (tid, name)
        summary = self._operation_summaries.get(key)
        elapsed = completed - started
        cpu = cpu_finished - cpu_started
        if summary is None:
            self._operation_summaries[key] = {
                "tid": tid, "operation": name, "count": 1,
                "first_started_ns": started, "last_completed_ns": completed,
                "elapsed_total_ns": elapsed, "thread_cpu_total_ns": cpu,
                "failed_count": int(not succeeded),
                "max_elapsed_record": row, "max_thread_cpu_record": row,
            }
            return
        summary["count"] += 1
        summary["last_completed_ns"] = completed
        summary["elapsed_total_ns"] += elapsed
        summary["thread_cpu_total_ns"] += cpu
        summary["failed_count"] += int(not succeeded)
        previous = summary["max_elapsed_record"]
        if elapsed > previous[4] - previous[3]:
            summary["max_elapsed_record"] = row
        previous = summary["max_thread_cpu_record"]
        if cpu > previous[6] - previous[5]:
            summary["max_thread_cpu_record"] = row

    def _gc_callback(self, phase, info):
        tid = threading.get_native_id()
        key = (tid, info["generation"])
        if phase == "start":
            self._active_gc[key] = (monotonic_ns(), thread_time_ns())
        else:
            started, cpu_started = self._active_gc.pop(key)
            cpu_finished = thread_time_ns()
            completed = monotonic_ns()
            self._gc_count += 1
            self._gc_records.append((
                self._gc_count, tid, info["generation"], started, completed,
                cpu_started, cpu_finished, info["collected"], info["uncollectable"],
            ))

    def close(self) -> None:
        if self._is_closed:
            return
        gc.callbacks.remove(self._gc_callback)
        self._is_closed = True
        self.output.parent.mkdir(parents=True, exist_ok=True)
        result = {
            "clock": "CLOCK_MONOTONIC", "boot_id": self.boot_id, "pid": self.pid,
            "operation_columns": [
                "sequence", "operation", "tid", "started_ns", "completed_ns",
                "thread_cpu_started_ns", "thread_cpu_completed_ns", "succeeded",
            ],
            "gc_columns": [
                "sequence", "tid", "generation", "started_ns", "completed_ns",
                "thread_cpu_started_ns", "thread_cpu_completed_ns",
                "collected", "uncollectable",
            ],
            "metadata": self.metadata,
            "operation_count": self._record_count,
            "whole_window_operation_summaries": list(self._operation_summaries.values()),
            "summary_scope": "completed operations only; nested scopes overlap; not scheduler attribution",
            "old_operation_records_evicted": self._record_count - len(self._records),
            "gc_count": self._gc_count,
            "old_gc_records_evicted": self._gc_count - len(self._gc_records),
            "operations": list(self._records), "gc_events": list(self._gc_records),
            "automatic_gc_enabled": gc.isenabled(), "gc_thresholds": gc.get_threshold(),
            "freeze_count": gc.get_freeze_count(),
            "persistence": "memory-only until shutdown; abrupt process death can lose all records",
            "truncation": "bounded recent-window rings with whole-window completed-operation extrema; evictions counted",
        }
        with self.output.open("x", encoding="utf-8") as stream:
            json.dump(result, stream, indent=2)
