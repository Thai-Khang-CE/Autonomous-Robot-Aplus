"""Optional asynchronous, append-only command-path trace for simulation qualification."""
import json
import os
from queue import SimpleQueue, Empty, Full
from threading import Thread, get_native_id
from time import get_clock_info, monotonic_ns, thread_time_ns
from uuid import uuid4

_MONOTONIC_IMPLEMENTATION = get_clock_info("monotonic").implementation
_TRACE_CLOCK = ("CLOCK_MONOTONIC" if _MONOTONIC_IMPLEMENTATION == "clock_gettime(CLOCK_MONOTONIC)"
                else _MONOTONIC_IMPLEMENTATION)
_PATH = os.environ.get("ROBOT_APLUS_TRACE_PATH")
_BOOT = open("/proc/sys/kernel/random/boot_id", encoding="utf-8").read().strip()
class _TraceQueue:
    """Bounded records using nonblocking CPython SimpleQueue operations.

    Capacity tokens avoid qsize races. The shutdown marker has one reserved
    control slot, so a full diagnostic queue cannot prevent writer shutdown.
    """
    def __init__(self, capacity=8192):
        self._records = SimpleQueue()
        self._slots = SimpleQueue()
        for _ in range(capacity):
            self._slots.put(None)

    def put_nowait(self, record):
        try:
            self._slots.get_nowait()
        except Empty:
            raise Full from None
        try:
            self._records.put(record)
        except BaseException:
            self._slots.put(None)
            raise

    def get(self):
        record = self._records.get()
        if record is not None:
            self._slots.put(None)
        return record

    def close(self):
        self._records.put(None)


_QUEUE = _TraceQueue()
_DROPPED = 0
_WRITTEN = 0
_WRITER_ERROR = None
_WRITER = None


def _writer():
    global _WRITTEN, _WRITER_ERROR
    try:
        os.makedirs(os.path.dirname(_PATH), exist_ok=True)
        with open(_PATH, "a", encoding="utf-8", buffering=1) as stream:
            while True:
                event = _QUEUE.get()
                if event is None:
                    stream.flush()
                    os.fsync(stream.fileno())
                    return
                stream.write(json.dumps(event, separators=(",", ":")) + "\n")
                stream.flush()
                _WRITTEN += 1
    except Exception as exc:
        _WRITER_ERROR = repr(exc)


if _PATH:
    _WRITER = Thread(target=_writer, name="command-trace-writer", daemon=True)
    _WRITER.start()


def trace_event(event, **fields):
    global _DROPPED
    if not _PATH:
        return
    if os.environ.get("ROBOT_APLUS_TRACE_MODE") == "minimal" and event in (
        "timer_start", "downstream_status"
    ):
        return
    record = {"clock": _TRACE_CLOCK, "tid": get_native_id(), "thread_cpu_ns": thread_time_ns(), "event": event, "monotonic_ns": monotonic_ns(), "boot_id": _BOOT,
              "pid": os.getpid(), **fields,
              "emitter_pid": os.getpid(), "emitter_boot_id": _BOOT}
    try:
        _QUEUE.put_nowait(record)
    except Full:
        _DROPPED += 1



def trace_visibility_barrier(*, through_tick_started_monotonic_ns):
    """Queue a FIFO marker after a worker tick for the reader to observe on disk.

    The writer flushes every JSONL record. Seeing this marker in the trace therefore
    proves that all records queued before it are complete and readable, without
    blocking the policy timer on file I/O.
    """
    global _DROPPED
    if (not _PATH or _WRITER is None or not _WRITER.is_alive()
            or _WRITER_ERROR is not None or _DROPPED != 0
            or type(through_tick_started_monotonic_ns) is not int
            or through_tick_started_monotonic_ns <= 0):
        return None
    barrier_id = uuid4().hex
    record = {
        "clock": _TRACE_CLOCK,
        "tid": get_native_id(),
        "thread_cpu_ns": thread_time_ns(),
        "event": "trace_visibility_barrier",
        "monotonic_ns": monotonic_ns(),
        "boot_id": _BOOT,
        "pid": os.getpid(),
        "emitter_pid": os.getpid(),
        "emitter_boot_id": _BOOT,
        "barrier_id": barrier_id,
        "through_tick_started_monotonic_ns": through_tick_started_monotonic_ns,
    }
    try:
        _QUEUE.put_nowait(record)
    except Full:
        _DROPPED += 1
        return None
    return barrier_id


def trace_close():
    if not _PATH:
        return
    _QUEUE.close()
    _WRITER.join(timeout=2.0)
    summary = {"pid": os.getpid(), "boot_id": _BOOT,
               "monotonic_ns": monotonic_ns(), "written": _WRITTEN,
               "dropped": _DROPPED, "error": _WRITER_ERROR,
               "completed": not _WRITER.is_alive() and _WRITER_ERROR is None}
    with open(_PATH + ".summary.json", "x", encoding="utf-8") as file:
        json.dump(summary, file)
        file.flush()
        os.fsync(file.fileno())
