"""Correlate policy-worker decisions with observed private-topic candidates."""

import json
import math
from pathlib import Path
from typing import Iterable


CandidateRow = tuple[float, float, float, float, int]


def read_complete_policy_trace(path: Path) -> list[dict]:
    """Read complete JSONL records while tolerating a partial final write."""
    try:
        contents = path.read_text(encoding="utf-8")
    except OSError:
        return []
    lines = contents.splitlines()
    if contents and not contents.endswith("\n") and lines:
        lines.pop()
    records = []
    for line in lines:
        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(record, dict):
            records.append(record)
    return records


def find_applied_nonzero_candidate(
    trace_records: Iterable[dict], candidate_rows: Iterable[CandidateRow],
) -> dict | None:
    """Require an observed candidate matching an applied decision in the same tick.

    The candidate topic has no diagnostic sequence field. The worker already stamps
    its private TwistStamped with the tick CLOCK_MONOTONIC start; its side-channel
    trace records that identical integer nanosecond value at both decision and
    candidate events, allowing exact local correlation without changing the ROS type.
    """
    decisions = {}
    traced_candidates = {}
    for record in trace_records:
        try:
            tick = int(record["tick_started_monotonic_ns"])
        except (KeyError, TypeError, ValueError):
            continue
        if record.get("event") == "policy_feedback_decision":
            decisions[tick] = record.get("reason")
        elif record.get("event") == "policy_candidate":
            try:
                traced_candidates[tick] = (
                    float(record["linear_x"]), float(record["angular_z"]),
                )
            except (KeyError, TypeError, ValueError):
                continue

    for receipt_wall, created_wall, linear, angular, created_ns in candidate_rows:
        if not (math.isfinite(linear) and math.isfinite(angular)):
            continue
        if linear == 0.0 and angular == 0.0:
            continue
        if decisions.get(created_ns) != "applied":
            continue
        traced = traced_candidates.get(created_ns)
        if traced is None or not (
            math.isclose(linear, traced[0], rel_tol=0.0, abs_tol=1e-12)
            and math.isclose(angular, traced[1], rel_tol=0.0, abs_tol=1e-12)
        ):
            continue
        return {
            "tick_started_monotonic_ns": created_ns,
            "candidate_received_wall_s": receipt_wall,
            "candidate_created_monotonic_s": created_wall,
            "linear_x": linear,
            "angular_z": angular,
        }
    return None
