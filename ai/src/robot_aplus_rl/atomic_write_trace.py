"""Opt-in internal timing of atomic heartbeat writes in diagnostic harnesses.

The normal helper is untouched. Install only before harness worker threads start,
and restore after they stop. The recorder retains bounded in-memory boundaries;
it does not persist records during the measured write or survive SIGKILL.
"""
from contextlib import contextmanager
import json
import os
import time

from . import independent_abort


def observed_atomic_write(path, value, *, durable, recorder):
    measure = recorder.measure
    temporary = measure(
        "heartbeat_atomic_path",
        lambda: path.with_name(path.name + f".{os.getpid()}.{time.monotonic_ns()}.tmp"),
    )
    stream = measure("heartbeat_atomic_open", temporary.open, "x", encoding="utf-8")
    try:
        measure("heartbeat_atomic_json_dump", json.dump, value, stream, separators=(",", ":"))
        measure("heartbeat_atomic_flush", stream.flush)
        if durable:
            measure("heartbeat_atomic_fsync", os.fsync, stream.fileno())
    finally:
        # TextIOWrapper.__exit__ in the normal helper also closes on write errors.
        measure("heartbeat_atomic_close", stream.close)
    measure("heartbeat_atomic_replace", os.replace, temporary, path)


@contextmanager
def observe_heartbeat_writes(recorder):
    """Temporarily trace only heartbeat.json; never swallow write/trace errors."""
    original = independent_abort.write_json_atomic
    if getattr(original, "heartbeat_phase_diagnostic", False):
        raise RuntimeError("heartbeat write diagnostic already installed")

    def observed(path, value, *, durable=True):
        if path.name != "heartbeat.json":
            return original(path, value, durable=durable)
        return observed_atomic_write(path, value, durable=durable, recorder=recorder)

    observed.heartbeat_phase_diagnostic = True
    independent_abort.write_json_atomic = observed
    try:
        yield
    finally:
        independent_abort.write_json_atomic = original
