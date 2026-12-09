"""Read-only downstream probe isolated from Python transport subscriber callbacks."""
from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import time
from collections.abc import Callable

ESTOP_SERVICE = "/model/robot_aplus/command_watchdog/estop"


def validate_probe_result(stdout: str, *, returncode: int, expected_pid: int,
                          boot_id: str, service: str, started_ns: int,
                          completed_ns: int) -> dict:
    rows = [json.loads(line) for line in stdout.splitlines() if line.strip()]
    if len(rows) != 2 or [row.get("event") for row in rows] != ["probe_start", "probe_result"]:
        raise RuntimeError("incomplete native watchdog probe evidence")
    start, result = rows
    for row in rows:
        if (row.get("clock") != "CLOCK_MONOTONIC" or row.get("boot_id") != boot_id
                or row.get("pid") != expected_pid or row.get("tid") != expected_pid
                or row.get("service") != service or row.get("request_data") is not False
                or row.get("timeout_ms") != 1500):
            raise RuntimeError("native watchdog probe identity or request mismatch")
    stamps = [start.get("monotonic_ns"), result.get("started_ns"),
              result.get("requested_ns"), result.get("completed_ns")]
    if (any(type(value) is not int for value in stamps)
            or not started_ns <= stamps[0] == stamps[1] <= stamps[2] <= stamps[3] <= completed_ns):
        raise RuntimeError("native watchdog probe clock boundary mismatch")
    if (returncode != 0 or result.get("request_executed") is not True
            or result.get("service_success") is not True
            or result.get("response_data") is not False or result.get("ready") is not True):
        raise RuntimeError("native watchdog probe rejected: " + json.dumps(result, sort_keys=True))
    return result


def probe_watchdog_readiness(executable: Path, trace_path: Path, *,
                             env: dict[str, str] | None = None,
                             keepalive: Callable[[], None] | None = None,
                             service: str = ESTOP_SERVICE) -> dict:
    """Perform one native request; preserve raw results and fail on any uncertainty."""
    command = [str(executable), service]
    boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    started_ns = time.monotonic_ns()
    record = {"event": "readiness_probe", "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
              "caller_pid": os.getpid(), "started_ns": started_ns, "command": command}
    stdout_path = trace_path.with_suffix(".native.jsonl")
    stderr_path = trace_path.with_suffix(".stderr")
    process = None
    trace_path.parent.mkdir(parents=True, exist_ok=True)
    with trace_path.open("x", encoding="utf-8") as trace:
        try:
            with stdout_path.open("x", encoding="utf-8") as out, stderr_path.open("x", encoding="utf-8") as err:
                process = subprocess.Popen(command, stdout=out, stderr=err, env=env)
                record["child_pid"] = process.pid
                deadline = time.monotonic() + 2.25
                while process.poll() is None:
                    if keepalive is not None:
                        keepalive()
                    if time.monotonic() >= deadline:
                        raise TimeoutError("native watchdog probe exceeded 2.25 s process deadline")
                    time.sleep(0.005)
            record["returncode"] = process.returncode
            record["completed_ns"] = time.monotonic_ns()
            record["native_result"] = validate_probe_result(
                stdout_path.read_text(), returncode=process.returncode,
                expected_pid=process.pid, boot_id=boot_id, service=service,
                started_ns=started_ns, completed_ns=record["completed_ns"],
            )
            record["accepted"] = True
            return record
        except BaseException as exc:
            record["accepted"] = False
            record["error"] = repr(exc)
            raise
        finally:
            if process is not None:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=0.5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=0.5)
                record["returncode"] = process.returncode
            record["completed_ns"] = time.monotonic_ns()
            trace.write(json.dumps(record, sort_keys=True) + "\n")
            trace.flush()
