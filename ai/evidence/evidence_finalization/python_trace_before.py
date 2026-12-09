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


def _writer():
    if not _PATH:
        return
    os.makedirs(os.path.dirname(_PATH), exist_ok=True)
    with open(_PATH, "a", encoding="utf-8", buffering=1) as stream:
        while True:
            event = _QUEUE.get()
            if event is None:
                return
            stream.write(json.dumps(event, separators=(",", ":")) + "\n")
            stream.flush()


if _PATH:
    Thread(target=_writer, name="command-trace-writer", daemon=True).start()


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
    try:
        _QUEUE.put_nowait(record)
    except Full:
        _DROPPED += 1


def trace_close():
    if _PATH:
        _QUEUE.put(None)

