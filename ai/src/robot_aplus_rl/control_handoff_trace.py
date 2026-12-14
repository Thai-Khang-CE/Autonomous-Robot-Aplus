"""In-memory timing boundaries for the simulation harness control handoff.

No file I/O, locks or logging are added to the measured operation. Records are
exported by the harness after stop/cleanup. Abrupt SIGKILL can lose these records;
the independent abort process and downstream watchdog retain their own traces.
"""
from time import monotonic_ns, thread_time_ns


def measure_handoff(records, name, operation, *args, **kwargs):
    started = monotonic_ns()
    cpu_started = thread_time_ns()
    succeeded = False
    try:
        value = operation(*args, **kwargs)
        succeeded = True
        return value
    finally:
        cpu_finished = thread_time_ns()
        completed = monotonic_ns()
        records.append({"sequence": len(records) + 1, "operation": name,
                        "clock": "CLOCK_MONOTONIC", "started_ns": started,
                        "completed_ns": completed,
                        "thread_cpu_started_ns": cpu_started,
                        "thread_cpu_finished_ns": cpu_finished,
                        "succeeded": succeeded})
