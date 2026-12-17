"""Small, independently durable evidence writes for failed Stage C runs."""

from __future__ import annotations

import csv
import json
import os
from pathlib import Path
import time
from typing import Iterable, Sequence


def require_completed_watchdog_trace(output: Path, *, boot_id: str, process_id: int) -> dict:
    """Reject incomplete export or forced simulator teardown, after control stops."""
    try:
        summary = json.loads((output / "watchdog.jsonl.summary.json").read_text())
        cleanup = json.loads((output / "simulation.cleanup.json").read_text())
        written_events = 0
        with (output / "watchdog.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                written_events += 1
                row = json.loads(line)
                if (not line.endswith("\n") or not isinstance(row, dict)
                        or row.get("sequence") != written_events
                        or row.get("pid") != process_id or row.get("boot_id") != boot_id
                        or row.get("clock") != "CLOCK_MONOTONIC"):
                    raise RuntimeError("watchdog trace identity, drainage or completeness failed")
    except (OSError, ValueError) as exc:
        raise RuntimeError("incomplete watchdog/cleanup evidence") from exc
    if (not written_events
            or summary.get("writer_joined") is not True or summary.get("dropped") != 0
            or summary.get("boot_id") != boot_id or summary.get("pid") != process_id
            or summary.get("written_through_sequence") != written_events):
        raise RuntimeError("watchdog trace identity, drainage or completeness failed")
    signals = cleanup.get("signals_sent")
    if (not isinstance(signals, dict) or cleanup.get("remaining_live_members") != []
            or signals.get("SIGTERM", []) or signals.get("SIGKILL", [])):
        raise RuntimeError("simulator required forced teardown or lacks completion evidence")
    return {"verified": True, "process_id": process_id, "boot_id": boot_id,
            "written_events": written_events, "forced_teardown": False}


def _create_csv(path: Path, header: Sequence[str], rows: Iterable[Sequence[object]]) -> None:
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)
        stream.flush()
        os.fsync(stream.fileno())


def _create_json(path: Path, value: object) -> None:
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())


def write_failure_observation_artifacts(
    output: Path,
    *,
    event_id: str,
    boot_id: str,
    failure_wall_s: float | None,
    executor_thread_alive: bool,
    odometry_rows: Sequence[Sequence[object]],
    final_command_rows: Sequence[Sequence[object]],
    watchdog_rows: Sequence[Sequence[object]],
    latest_odometry_velocity: Sequence[float] | None,
    latest_odometry_pose: Sequence[float] | None,
    latest_watchdog_state: str | None,
    latest_watchdog_wheel_targets_zero: bool | None,
    latest_watchdog_source_wall_s: float | None,
    latest_simulation_time_s: float | None,
) -> list[dict[str, str]]:
    """Persist core stop evidence without one failed write hiding the rest.

    Files are created exclusively: an existing artifact is preserved and reported,
    never truncated. This runs during exception cleanup after stop is requested.
    """
    output.mkdir(parents=True, exist_ok=True)
    artifacts = (
        (
            "odometry_samples.csv",
            ("receipt_wall", "odometry_sim_time_s", "x", "y", "yaw",
             "linear_mps", "angular_radps"),
            odometry_rows,
        ),
        (
            "final_commands.csv",
            ("receipt_wall", "linear_x", "angular_z"),
            final_command_rows,
        ),
        (
            "watchdog_status.csv",
            ("receipt_wall", "status"),
            watchdog_rows,
        ),
    )
    statuses: list[dict[str, str]] = []
    for name, header, rows in artifacts:
        try:
            _create_csv(output / name, header, rows)
            statuses.append({"path": name, "status": "written"})
        except FileExistsError:
            statuses.append({"path": name, "status": "preserved_existing"})
        except Exception as exc:
            statuses.append({"path": name, "status": "error", "detail": repr(exc)})

    snapshot = {
        "event_id": event_id,
        "clock": "CLOCK_MONOTONIC",
        "boot_id": boot_id,
        "failure_wall_s": failure_wall_s,
        "snapshot_wall_s": time.monotonic(),
        "executor_thread_alive_at_snapshot": executor_thread_alive,
        "odom_sample_count": len(odometry_rows),
        "ground_truth_status_count": len(watchdog_rows),
        "final_command_count": len(final_command_rows),
        "final_nonzero_command_count": sum(
            len(row) >= 3 and (row[1] != 0.0 or row[2] != 0.0)
            for row in final_command_rows
        ),
        "latest_odometry_velocity": latest_odometry_velocity,
        "latest_odometry_pose": latest_odometry_pose,
        "latest_watchdog_state": latest_watchdog_state,
        "latest_watchdog_wheel_targets_zero": latest_watchdog_wheel_targets_zero,
        "latest_watchdog_source_wall_s": latest_watchdog_source_wall_s,
        "latest_simulation_time_s": latest_simulation_time_s,
        "stop_latency_verified": False,
        "note": "Diagnostic snapshot only; it is not a stopped-state dwell acceptance result.",
    }
    try:
        _create_json(output / "exception_stop_observation.json", snapshot)
        statuses.append({"path": "exception_stop_observation.json", "status": "written"})
    except FileExistsError:
        statuses.append({"path": "exception_stop_observation.json", "status": "preserved_existing"})
    except Exception as exc:
        statuses.append({
            "path": "exception_stop_observation.json", "status": "error", "detail": repr(exc)
        })
    return statuses
