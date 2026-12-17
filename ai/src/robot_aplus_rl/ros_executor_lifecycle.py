"""Cooperatively stop an observer executor before destroying its ROS guards."""
from __future__ import annotations

import threading
import time
import traceback


class ObserverExecutorThread(threading.Thread):
    """One spin owner; callbacks finish before executor shutdown is permitted."""

    def __init__(self, executor, *, name="navigation-readiness-executor", diagnostics=None):
        super().__init__(name=name, daemon=True)
        self._executor = executor
        self.diagnostics = diagnostics
        self.native_tid = None
        self._has_stop_request = threading.Event()
        self.failure = None
        self.failure_traceback = None
        self.started_ns = None
        self.stopped_ns = None

    def run(self):
        self.started_ns = time.monotonic_ns()
        self.native_tid = threading.get_native_id()
        try:
            while not self._has_stop_request.is_set() and self._executor.context.ok():
                if self.diagnostics is None:
                    self._executor.spin_once(timeout_sec=0.05)
                else:
                    self.diagnostics.measure(
                        "observer_spin_once", self._executor.spin_once, timeout_sec=0.05
                    )
        except BaseException as error:
            # Preserve the original error for the controlling thread; never resume.
            self.failure = error
            self.failure_traceback = traceback.format_exc()
        finally:
            self.stopped_ns = time.monotonic_ns()

    def require_healthy(self):
        if self.failure is not None:
            raise RuntimeError("ROS readiness executor callback failed") from self.failure
        if not self.is_alive():
            raise RuntimeError("ROS readiness executor stopped unexpectedly")

    def request_stop(self):
        self._has_stop_request.set()

    def stop_and_shutdown(self, *, timeout_sec=2.0):
        self.request_stop()
        self.join(timeout=timeout_sec)
        if self.is_alive():
            # No guard/node/context destruction is safe while spin is still active.
            raise RuntimeError("readiness executor thread did not stop before shutdown")
        if not self._executor.shutdown(timeout_sec=timeout_sec):
            raise RuntimeError("readiness executor shutdown did not complete")
        if self.failure is not None:
            raise RuntimeError("ROS readiness executor callback failed") from self.failure

    def lifecycle_record(self):
        return {
            "clock": "CLOCK_MONOTONIC",
            "native_tid": self.native_tid,
            "tid_namespace": "distribution-local; not a kernel ftrace identifier",
            "started_ns": self.started_ns,
            "stopped_ns": self.stopped_ns,
            "has_stop_request": self._has_stop_request.is_set(),
            "thread_alive": self.is_alive(),
            "failure_type": type(self.failure).__name__ if self.failure is not None else None,
            "failure_message": str(self.failure) if self.failure is not None else None,
            "failure_traceback": self.failure_traceback,
        }
