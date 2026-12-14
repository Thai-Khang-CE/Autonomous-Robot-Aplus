#!/usr/bin/env python3
"""Independent Gazebo emergency-stop guard for one bounded navigation episode."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import time

from robot_aplus_rl.independent_abort import validate_stop_schedule, write_json_atomic


ESTOP_SERVICE = "/model/robot_aplus/command_watchdog/estop"


def _append_event(path: Path, event: str, **fields: object) -> None:
    row = {
        "event": event,
        "clock": "CLOCK_MONOTONIC",
        "monotonic_ns": time.monotonic_ns(),
        "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
        "pid": os.getpid(),
        **fields,
    }
    with path.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(row, separators=(",", ":")) + "\n")
        stream.flush()
        os.fsync(stream.fileno())


def _read_object(path: Path) -> dict | None:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None
    except (OSError, json.JSONDecodeError):
        return {}
    return value if isinstance(value, dict) else {}


def _native_stop_client(probe_log: Path):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.transport13 import Node

    if not os.environ.get("GZ_PARTITION"):
        raise RuntimeError("native abort requires an explicit isolated Gazebo partition")
    node = Node()

    def request_stop(value: bool):
        return node.request(ESTOP_SERVICE, Boolean(data=value), Boolean, Boolean, 1500)

    from ament_index_python.packages import get_package_prefix
    from robot_aplus_rl.watchdog_readiness_probe import probe_watchdog_readiness

    probe_watchdog_readiness(
        Path(get_package_prefix("robot_aplus_simulation")) /
        "lib/robot_aplus_simulation/watchdog_readiness_probe", probe_log,
    )
    return request_stop


def run_scheduled(schedule_path: Path, ready_path: Path, log_path: Path) -> int:
    """Prepare transport before authorization, then send one deadline-bound E-stop.

    Missing, late or invalid scheduling data causes an immediate stop and failure.
    There is no subscription, policy inference, ROS executor or retry in this process.
    """
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    with log_path.open("x", encoding="utf-8"):
        pass
    if ready_path.exists() or schedule_path.exists():
        raise FileExistsError("scheduled abort requires fresh paths")
    _append_event(log_path, "scheduled_client_start")
    request = _native_stop_client(log_path.with_suffix(".readiness.json"))
    _append_event(log_path, "warmup_request_call", request_data=False)
    started = time.monotonic_ns()
    ok, response = request(False)
    completed = time.monotonic_ns()
    success = bool(ok and response is not None and not response.data)
    _append_event(log_path, "warmup_request_return", requested_ns=started,
                  completed_ns=completed, success=success, response_data=bool(response and response.data))
    if not success:
        return 1  # Parent may never authorize motion without the ready record.
    write_json_atomic(ready_path, {
        "event": "scheduled_client_ready", "clock": "CLOCK_MONOTONIC",
        "boot_id": boot, "pid": os.getpid(), "monotonic_ns": time.monotonic_ns(),
        "transport": "gazebo_native", "warmup_success": True,
    })
    wait_deadline = time.monotonic_ns() + 8_000_000_000
    schedule = None
    while schedule is None and time.monotonic_ns() < wait_deadline:
        schedule = _read_object(schedule_path)
        if schedule is None:
            time.sleep(0.005)
    valid = False
    deadline = None
    try:
        deadline = validate_stop_schedule(schedule or {}, boot_id=boot, now_ns=time.monotonic_ns())
        valid = True
    except ValueError as exc:
        _append_event(log_path, "schedule_rejected", error=str(exc))
    if valid:
        _append_event(log_path, "schedule_accepted", schedule=schedule)
        while time.monotonic_ns() < deadline:
            time.sleep(min(0.005, max(0, deadline - time.monotonic_ns()) / 1e9))
    event_id = (schedule or {}).get("event_id", "invalid-scheduled-stop")
    _append_event(log_path, "stop_request_call", event_id=event_id, deadline_ns=deadline,
                  valid_schedule=valid, request_data=True)
    requested = time.monotonic_ns()
    try:
        ok, response = request(True)
        completed = time.monotonic_ns()
        success = bool(ok and response is not None and response.data)
        _append_event(log_path, "stop_request_return", event_id=event_id,
                      requested_ns=requested, completed_ns=completed, success=success,
                      response_data=bool(response and response.data), deadline_ns=deadline)
        return 0 if valid and success else 1
    except Exception as exc:
        _append_event(log_path, "stop_request_error", event_id=event_id, error=repr(exc))
        return 1


def run(heartbeat_path: Path, trigger_path: Path, log_path: Path,
        *, lease_s: float, wall_timeout_s: float, ready_path: Path | None = None,
        startup_grace_s: float = 2.0, native_gazebo: bool = False) -> int:
    boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    native_request = _native_stop_client(log_path.with_suffix(".readiness.json")) if native_gazebo else None
    transport = "gazebo_native" if native_request is not None else "gazebo_cli"
    started_ns = time.monotonic_ns()
    deadline_ns = started_ns + int(wall_timeout_s * 1_000_000_000)
    lease_ns = int(lease_s * 1_000_000_000)
    if not 0.05 <= lease_s <= 0.300:
        raise ValueError("abort heartbeat lease must be between 50 and 300 ms")
    if wall_timeout_s <= lease_s or startup_grace_s <= 0.0:
        raise ValueError("wall timeout and startup grace must be positive and exceed the lease")
    log_path.parent.mkdir(parents=True, exist_ok=True)
    _append_event(log_path, "monitor_started", heartbeat_lease_s=lease_s,
                  startup_grace_s=startup_grace_s, wall_timeout_s=wall_timeout_s,
                  deadline_monotonic_ns=deadline_ns, transport=transport)
    if ready_path is not None:
        if ready_path.exists():
            raise FileExistsError("refusing to overwrite abort monitor ready marker")
        write_json_atomic(ready_path, {
            "event": "monitor_ready", "clock": "CLOCK_MONOTONIC",
            "monotonic_ns": time.monotonic_ns(), "boot_id": boot_id,
            "pid": os.getpid(), "heartbeat_lease_s": lease_s, "transport": transport,
        })
    reason = None
    trigger = None
    while reason is None:
        trigger = _read_object(trigger_path)
        if trigger is not None:
            if not trigger or not isinstance(trigger.get("event_id"), str):
                reason = "malformed_explicit_trigger"
            else:
                reason = "explicit_trigger"
        else:
            heartbeat = _read_object(heartbeat_path)
            # The producer can replace the heartbeat while the read is in progress.
            now_ns = time.monotonic_ns()
            if heartbeat is not None:
                try:
                    heartbeat_ns = int(heartbeat["monotonic_ns"])
                    heartbeat_boot = str(heartbeat["boot_id"])
                except (KeyError, TypeError, ValueError):
                    reason = "malformed_heartbeat"
                else:
                    age_ns = now_ns - heartbeat_ns
                    if heartbeat_boot != boot_id or age_ns < -2_000_000:
                        reason = "invalid_heartbeat_clock_domain"
                    elif age_ns > lease_ns:
                        reason = "heartbeat_expired"
            elif now_ns - started_ns > int(startup_grace_s * 1_000_000_000):
                reason = "heartbeat_missing"
            if reason is None and now_ns >= deadline_ns:
                reason = "wall_deadline"
        if reason is None:
            time.sleep(0.02)

    event_id = (
        trigger.get("event_id") if trigger and isinstance(trigger.get("event_id"), str)
        else f"gazebo-abort-{os.getpid()}-{started_ns}"
    )
    # Capture trigger time before dispatch. Durable evidence I/O must never
    # delay the emergency-stop request.
    triggered_ns = time.monotonic_ns()
    try:
        if native_request is not None:
            ok, response = native_request(True)
            success = bool(ok and response is not None and response.data)
            result_fields = {"transport": transport, "success": success,
                             "response": bool(response and response.data)}
        else:
            result = subprocess.run(
                ["gz", "service", "-s", ESTOP_SERVICE, "--reqtype", "gz.msgs.Boolean",
                 "--reptype", "gz.msgs.Boolean", "--timeout", "1500", "--req", "data: true"],
                env=os.environ.copy(), text=True, capture_output=True, timeout=2.5, check=False,
            )
            success = result.returncode == 0 and "data: true" in result.stdout.lower()
            result_fields = {"returncode": result.returncode, "success": success,
                             "stdout": result.stdout[-1000:], "stderr": result.stderr[-1000:]}
    except Exception as exc:
        completion_event = "abort_service_error"
        result_fields = {"error": repr(exc)}
        success = False
    else:
        completion_event = "abort_service_result"
    completed_ns = time.monotonic_ns()
    _append_event(log_path, "abort_triggered", reason=reason, event_id=event_id,
                  trigger=trigger, monotonic_ns=triggered_ns)
    _append_event(log_path, completion_event, reason=reason, event_id=event_id,
                  monotonic_ns=completed_ns, **result_fields)
    return 0 if success else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--heartbeat", type=Path)
    parser.add_argument("--trigger", type=Path)
    parser.add_argument("--schedule", type=Path)
    parser.add_argument("--log", required=True, type=Path)
    parser.add_argument("--lease-ms", type=float, default=250.0)
    parser.add_argument("--wall-timeout-s", type=float, default=500.0)
    parser.add_argument("--ready", type=Path)
    parser.add_argument("--native-gazebo", action="store_true")
    parser.add_argument("--startup-grace-s", type=float, default=2.0)
    args = parser.parse_args()
    if args.schedule is not None:
        if args.ready is None or args.heartbeat is not None or args.trigger is not None:
            parser.error("--schedule requires --ready and excludes heartbeat/trigger")
        return run_scheduled(args.schedule, args.ready, args.log)
    if args.heartbeat is None or args.trigger is None:
        parser.error("heartbeat mode requires --heartbeat and --trigger")
    return run(args.heartbeat, args.trigger, args.log,
               lease_s=args.lease_ms / 1000.0, wall_timeout_s=args.wall_timeout_s,
               ready_path=args.ready, startup_grace_s=args.startup_grace_s, native_gazebo=args.native_gazebo)


if __name__ == "__main__":
    raise SystemExit(main())
