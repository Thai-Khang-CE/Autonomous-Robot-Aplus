"""Optional asynchronous, append-only command-path trace for simulation qualification."""
import json
import os
from queue import Queue, Full
from threading import Thread, get_native_id
from time import monotonic_ns, thread_time_ns

_PATH = os.environ.get("ROBOT_APLUS_TRACE_PATH")
_BOOT = open("/proc/sys/kernel/random/boot_id", encoding="utf-8").read().strip()
_QUEUE = Queue(maxsize=8192)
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
        "timer_start", "timer_end", "downstream_status"
    ):
        return
    record = {"tid": get_native_id(), "thread_cpu_ns": thread_time_ns(), "event": event, "monotonic_ns": monotonic_ns(), "boot_id": _BOOT,
              "pid": os.getpid(), **fields}
    # Queue.put_nowait still blocks acquiring Queue.mutex. The control
    # thread must drop diagnostics instead of waiting for the writer lock.
    if not _QUEUE.not_full.acquire(blocking=False):
        _DROPPED += 1
        return
    try:
        if _QUEUE.maxsize > 0 and _QUEUE._qsize() >= _QUEUE.maxsize:
            _DROPPED += 1
            return
        _QUEUE._put(record)
        _QUEUE.unfinished_tasks += 1
        _QUEUE.not_empty.notify()
    finally:
        _QUEUE.not_full.release()


def trace_close():
    if not _PATH:
        return
    try:
        _QUEUE.put(None, timeout=2.0)
    except Full:
        pass
    _WRITER.join(timeout=2.0)
    summary = {"pid": os.getpid(), "boot_id": _BOOT,
               "monotonic_ns": monotonic_ns(), "written": _WRITTEN,
               "dropped": _DROPPED, "error": _WRITER_ERROR,
               "completed": not _WRITER.is_alive() and _WRITER_ERROR is None}
    with open(_PATH + ".summary.json", "x", encoding="utf-8") as file:
        json.dump(summary, file)
        file.flush()
        os.fsync(file.fileno())
