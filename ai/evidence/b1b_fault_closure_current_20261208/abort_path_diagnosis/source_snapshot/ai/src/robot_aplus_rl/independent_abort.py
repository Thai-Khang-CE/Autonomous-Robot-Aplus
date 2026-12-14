"""Atomic heartbeat and trigger helpers for the Gazebo-only abort monitor."""

from __future__ import annotations

import json
import os
from pathlib import Path
import time
from time import monotonic_ns
from typing import Any


def validate_stop_schedule(value: dict[str, Any], *, boot_id: str, now_ns: int) -> int:
    """Accept only a bounded, future deadline in the current monotonic boot."""
    if (value.get("clock") != "CLOCK_MONOTONIC" or value.get("boot_id") != boot_id
            or type(value.get("deadline_ns")) is not int
            or not isinstance(value.get("event_id"), str) or not value["event_id"]
            or not 0 < value["deadline_ns"] - now_ns <= 4_000_000_000):
        raise ValueError("invalid independent stop schedule")
    return value["deadline_ns"]


def write_json_atomic(path: Path, value: dict[str, Any], *, durable: bool = True) -> None:
    temporary = path.with_name(path.name + f".{os.getpid()}.{time.monotonic_ns()}.tmp")
    with temporary.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, separators=(",", ":"))
        stream.flush()
        if durable:
            os.fsync(stream.fileno())
    os.replace(temporary, path)


def refresh_heartbeat(path: Path, fields: dict[str, Any], previous_ns: int | None,
                      *, lease_ns: int) -> int:
    """Publish a live heartbeat. A missed lease always requires a new run."""
    started_ns = monotonic_ns()
    if previous_ns is not None and not 0 <= started_ns - previous_ns < lease_ns:
        raise RuntimeError("independent abort heartbeat lease interrupted before refresh")
    # Atomic replacement protects readers. Heartbeats are live state, not durable evidence.
    write_json_atomic(path, {**fields, "monotonic_ns": started_ns}, durable=False)
    completed_ns = monotonic_ns()
    earliest_ns = started_ns if previous_ns is None else previous_ns
    if not 0 <= completed_ns - earliest_ns < lease_ns:
        raise RuntimeError("independent abort heartbeat lease interrupted during refresh")
    return started_ns
