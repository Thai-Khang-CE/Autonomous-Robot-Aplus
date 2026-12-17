"""Bound cyclic collection deferral in the simulation harness control window.

Reference counting remains enabled. The independent guard and downstream
watchdog are separate processes and their safety/expiry behavior is unchanged.
"""
from __future__ import annotations

import gc
import os
from pathlib import Path
import platform
import resource
import sys
from time import monotonic_ns
from typing import Callable


def peak_rss_bytes() -> int:
    """Linux ru_maxrss is a high-water RSS in KiB, not current heap size."""
    return int(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss) * 1024


class ControlWindowCollection:
    """One bounded deferral; restore only after control processes are inactive.

    The callback is registered before ROS observer threads are started so a
    concurrent collection is visible. No collection is requested while another
    is in progress. Failure is sticky and never authorizes a retry or re-arm.
    """

    def __init__(
        self, *, max_duration_ns: int = 600_000_000_000,
        max_peak_rss_bytes: int = 1024 * 1024 * 1024,
        max_peak_growth_bytes: int = 256 * 1024 * 1024,
        clock: Callable[[], int] = monotonic_ns,
        rss: Callable[[], int] = peak_rss_bytes,
        collector=gc,
    ) -> None:
        if platform.python_implementation() != "CPython" or sys.platform != "linux":
            raise RuntimeError("collection window requires the tested Linux CPython runtime")
        if sys.version_info[:2] != (3, 12):
            raise RuntimeError("collection window requires the tested CPython 3.12 contract")
        if any(type(value) is not int or value <= 0 for value in (
            max_duration_ns, max_peak_rss_bytes, max_peak_growth_bytes
        )):
            raise ValueError("collection window limits must be positive integers")
        self._clock, self._rss, self._gc = clock, rss, collector
        self.max_duration_ns = max_duration_ns
        self.max_peak_rss_bytes = max_peak_rss_bytes
        self.max_peak_growth_bytes = max_peak_growth_bytes
        self.phase = "observing_disarmed"
        self.started_ns = None
        self.completed_ns = None
        self.baseline_peak_rss_bytes = None
        self.observed_peak_rss_bytes = 0
        self.check_count = 0
        self.violation = None
        self.restored = False
        self._collecting = 0
        self._deferred_collection_count = 0
        self._collection_events = []
        self._events_evicted = 0
        self.preparation = None
        self.restoration = None
        self._callback = self._collection_callback
        self._gc.callbacks.append(self._callback)

    def _collection_callback(self, phase, info):
        if phase == "start":
            self._collecting += 1
        else:
            self._collecting -= 1
        if self.phase == "deferred":
            if phase == "start":
                self._deferred_collection_count += 1
            if len(self._collection_events) < 8:
                self._collection_events.append({
                    "phase": phase, "generation": info["generation"],
                    "monotonic_ns": self._clock(), "pid": os.getpid(),
                })
            else:
                self._events_evicted += 1

    def _reject(self, reason):
        if self.violation is None:
            self.violation = reason
        raise RuntimeError(self.violation)

    def begin_disarmed(self, *, controls_disarmed: bool) -> None:
        if controls_disarmed is not True or self.phase != "observing_disarmed":
            self._reject("collection preparation requires one explicit disarmed boundary")
        if not self._gc.isenabled():
            self._reject("unexpected pre-existing disabled cyclic collector")
        self._gc.disable()
        try:
            if self._collecting != 0:
                self._reject("collection already in progress at disarmed preparation")
            self.phase = "preparing_disarmed"
            start = self._clock()
            collected = self._gc.collect(2)
            self.preparation = {
                "started_ns": start, "completed_ns": self._clock(),
                "collected": collected, "controls_disarmed": True,
            }
            baseline = self._rss()
            if type(baseline) is not int or not 0 < baseline < self.max_peak_rss_bytes:
                self._reject("collection window baseline RSS is invalid or over budget")
            self.baseline_peak_rss_bytes = baseline
            self.observed_peak_rss_bytes = baseline
            self.started_ns = self._clock()
            self.phase = "deferred"
        except BaseException:
            self._gc.enable()
            self.phase = "preparation_failed"
            raise

    def require_healthy(self) -> None:
        if self.phase != "deferred":
            if self.started_ns is None:
                return
            self._reject("collection window is not active")
        if self.violation is not None:
            raise RuntimeError(self.violation)
        if self._gc.isenabled() or self._deferred_collection_count:
            self._reject("cyclic collection enabled or observed inside control window")
        now = self._clock()
        if type(now) is not int or not 0 <= now - self.started_ns < self.max_duration_ns:
            self._reject("collection deferral duration exceeded or clock rewound")
        peak = self._rss()
        if type(peak) is not int or peak < self.baseline_peak_rss_bytes:
            self._reject("collection window RSS measurement invalid")
        self.check_count += 1
        self.observed_peak_rss_bytes = max(self.observed_peak_rss_bytes, peak)
        if peak >= self.max_peak_rss_bytes:
            self._reject("collection window absolute peak RSS budget exceeded")
        if peak - self.baseline_peak_rss_bytes >= self.max_peak_growth_bytes:
            self._reject("collection window peak RSS growth budget exceeded")

    def finish(self, *, controls_inactive: bool) -> None:
        if self.restored:
            return
        if self.started_ns is not None and controls_inactive is not True:
            self._reject("cannot restore collection before control shutdown is verified")
        error = None
        try:
            if self.started_ns is not None:
                try:
                    self.require_healthy()
                except RuntimeError as exc:
                    error = exc
                if self._collecting != 0:
                    self._reject("cannot explicitly collect during another collection")
                self.phase = "restoring_inactive"
                start = self._clock()
                collected = self._gc.collect(2)
                self.restoration = {
                    "started_ns": start, "completed_ns": self._clock(),
                    "collected": collected, "controls_inactive": True,
                }
        finally:
            if self.started_ns is not None or self.phase == "preparation_failed":
                self._gc.enable()
            self.completed_ns = self._clock()
            if self._callback in self._gc.callbacks:
                self._gc.callbacks.remove(self._callback)
            self.restored = True
            self.phase = "restored_inactive"
        if error is not None:
            raise error

    def record(self) -> dict:
        return {
            "clock": "CLOCK_MONOTONIC",
            "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
            "pid": os.getpid(), "phase": self.phase, "started_ns": self.started_ns,
            "completed_ns": self.completed_ns, "restored": self.restored,
            "automatic_gc_enabled_now": self._gc.isenabled(),
            "max_duration_ns": self.max_duration_ns,
            "max_peak_rss_bytes": self.max_peak_rss_bytes,
            "max_peak_growth_bytes": self.max_peak_growth_bytes,
            "baseline_peak_rss_bytes": self.baseline_peak_rss_bytes,
            "observed_peak_rss_bytes": self.observed_peak_rss_bytes,
            "check_count": self.check_count, "violation": self.violation,
            "deferred_collection_count": self._deferred_collection_count,
            "collection_events": self._collection_events,
            "collection_events_evicted": self._events_evicted,
            "preparation": self.preparation, "restoration": self.restoration,
            "scope": "Harness process only; reference counting remains enabled",
            "limits": "Peak RSS is not current heap size; checks are cooperative, not a kernel memory quota.",
        }
