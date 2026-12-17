"""Correlate policy-worker decisions with observed private-topic candidates."""

import json
import math
from pathlib import Path
from typing import Iterable


CandidateRow = tuple[float, float, float, float, int]


def worker_readiness_epoch_matches(
    status: dict, observer_epoch: object, watchdog_epoch: object,
) -> bool:
    """Require direct epoch agreement; do not infer offsets between independent counters."""
    worker_epoch = status.get("worker_epoch") if isinstance(status, dict) else None
    return (
        type(worker_epoch) is int and worker_epoch >= 0
        and type(observer_epoch) is int and observer_epoch >= 0
        and type(watchdog_epoch) is int and watchdog_epoch >= 0
        and worker_epoch == observer_epoch == watchdog_epoch
    )


def worker_input_session_crossed_boundary(status: object) -> bool:
    """Identify explicit epoch or localization boundaries in worker status.

    The worker's has_clock_rewound flag also means initial clock recovery is
    pending or the native clock monitor is not fresh. Those are not proof that
    activation crossed an epoch; the verifier must keep waiting while
    readiness remains false.
    """
    if not isinstance(status, dict):
        return True
    failures = status.get("failures", [])
    if not isinstance(failures, list) or any(not isinstance(item, str) for item in failures):
        return True
    if any("session_boundary" in item or "epoch_mismatch" in item for item in failures):
        return True
    reason = status.get("localization_reason")
    return isinstance(reason, str) and any(
        marker in reason
        for marker in ("boundary", "requires_new_session", "epoch_requires")
    )




def worker_policy_inference_state(trace_records: Iterable[dict], expected_epoch: object) -> dict:
    """Classify worker readiness; this diagnostic never authorizes arming."""
    if type(expected_epoch) is not int or expected_epoch < 0:
        return {"state": "waiting_for_expected_epoch", "hard_failure": False}
    records = list(trace_records)
    if any(row.get("event") == "localization_monitor_fault_latched"
           for row in records if isinstance(row, dict)):
        return {"state": "failed_closed", "hard_failure": True,
                "reason": "localization_monitor_fault_latched"}
    decisions = [row for row in records if isinstance(row, dict)
                 and row.get("event") == "policy_feedback_decision"]
    if not decisions:
        return {"state": "waiting_for_policy_decision", "hard_failure": False}
    if any(type(row.get("tick_started_monotonic_ns")) is not int for row in decisions):
        return {"state": "failed_closed", "hard_failure": True,
                "reason": "malformed_policy_decision_timestamp"}
    latest = max(decisions, key=lambda row: row["tick_started_monotonic_ns"])
    worker_epoch = latest.get("clock_epoch")
    tick_ns = latest["tick_started_monotonic_ns"]
    decision_ns = latest.get("monotonic_ns")
    reason = latest.get("reason")
    state = {
        "state": "waiting_for_applied_current_epoch_decision",
        "hard_failure": False,
        "reason": reason if isinstance(reason, str) else "malformed_policy_decision_reason",
        "worker_epoch": worker_epoch,
        "tick_started_monotonic_ns": tick_ns,
        "decision_monotonic_ns": decision_ns,
    }
    if type(worker_epoch) is not int or worker_epoch < 0:
        return {**state, "state": "failed_closed", "hard_failure": True,
                "reason": "malformed_worker_epoch"}
    if worker_epoch != expected_epoch:
        return {**state, "state": "failed_closed", "hard_failure": True,
                "reason": "worker_epoch_mismatch", "expected_epoch": expected_epoch}
    if type(decision_ns) is not int or decision_ns < tick_ns:
        return {**state, "state": "failed_closed", "hard_failure": True,
                "reason": "malformed_policy_decision_monotonic_time"}
    if worker_input_session_crossed_boundary(
        {"localization_reason": latest.get("localization_reason")}
    ):
        return {**state, "state": "failed_closed", "hard_failure": True,
                "reason": "localization_session_boundary"}
    invalidations = [row for row in records if isinstance(row, dict)
                     and row.get("event") == "policy_input_epoch_invalidated"
                     and type(row.get("monotonic_ns")) is int
                     and type(row.get("next_worker_epoch")) is int]
    boundary = max(invalidations, key=lambda row: row["monotonic_ns"], default=None)
    if boundary is not None:
        if decision_ns <= boundary["monotonic_ns"]:
            return {**state, "state": "failed_closed", "hard_failure": True,
                    "reason": "worker_epoch_transition_pending",
                    "next_worker_epoch": boundary["next_worker_epoch"]}
        if boundary["next_worker_epoch"] != expected_epoch:
            return {**state, "state": "failed_closed", "hard_failure": True,
                    "reason": "invalidated_worker_epoch_mismatch",
                    "next_worker_epoch": boundary["next_worker_epoch"],
                    "expected_epoch": expected_epoch}
    if reason != "applied":
        return state
    return {**state, "state": "applied_current_epoch"}



def worker_input_bootstrap_ready(
    status: object,
    observer_epoch: object,
    watchdog_epoch: object,
    *,
    now_monotonic_s: float,
    max_age_s: float,
) -> bool:
    """Require observed current inputs and matched localization readers before a fresh AMCL update.

    This is a disarmed subscription bootstrap only. It never authorizes policy motion;
    the later full localization-readiness check remains mandatory.
    """
    if not isinstance(status, dict):
        return False
    if (type(now_monotonic_s) not in (int, float) or not math.isfinite(now_monotonic_s)
            or type(max_age_s) not in (int, float) or not math.isfinite(max_age_s)
            or max_age_s <= 0.0):
        return False
    if (
        status.get("input_session_active") is not True
        or status.get("localization_required") is not True
        or status.get("has_clock_rewound") is not False
        or status.get("clock_publisher_count") != 1
        or status.get("ros_clock_publisher_count") != 1
        or status.get("gazebo_clock_publisher_count") != 1
        or status.get("diagnostic_only_not_arm_authorization") is not True
        or not worker_readiness_epoch_matches(status, observer_epoch, watchdog_epoch)
        or worker_input_session_crossed_boundary(status)
    ):
        return False

    def is_fresh_receipt(value: object) -> bool:
        return (
            type(value) in (int, float) and math.isfinite(value)
            and 0.0 <= now_monotonic_s - float(value) <= max_age_s
        )

    def is_fresh_source(value: object, current: object) -> bool:
        if (type(value) not in (int, float) or not math.isfinite(value)
                or type(current) not in (int, float) or not math.isfinite(current)):
            return False
        age = float(current) - float(value)
        return -0.15 <= age <= max_age_s

    checked_at = status.get("checked_monotonic_s")
    if not is_fresh_receipt(checked_at):
        return False
    clock_age = status.get("clock_age_s")
    if (type(clock_age) not in (int, float) or not math.isfinite(clock_age)
            or not 0.0 <= clock_age <= max_age_s):
        return False

    inputs = status.get("input_delivery")
    subscriptions = status.get("localization_subscriptions")
    current_sim_time = status.get("sim_time_s")
    if not isinstance(inputs, dict) or not isinstance(subscriptions, dict):
        return False
    if subscriptions.get("has_matched_subscriptions") is not True:
        return False
    if inputs.get("diagnostic_only_not_arm_authorization") is not True:
        return False
    if inputs.get("goal_frame_id") != "map":
        return False
    for received_key, source_key in (
        ("scan_received_monotonic_s", "scan_source_sim_time_s"),
        ("odometry_received_monotonic_s", "odometry_source_sim_time_s"),
        ("goal_received_monotonic_s", "goal_source_sim_time_s"),
    ):
        if (not is_fresh_receipt(inputs.get(received_key))
                or not is_fresh_source(inputs.get(source_key), current_sim_time)):
            return False
    return True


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
    trace_records: Iterable[dict],
    candidate_rows: Iterable[CandidateRow],
    *,
    now_wall_s: float | None = None,
    max_age_s: float | None = None,
    expected_epoch: int | None = None,
) -> dict | None:
    """Return fresh observed nonzero output from an applied, current-epoch tick.

    Candidate receipt alone cannot prove that the worker still has current inputs.
    A worker epoch invalidation creates a hard evidence boundary: only a later
    applied decision and matching candidate in the new epoch may satisfy this gate.
    """
    if max_age_s is not None:
        if (type(max_age_s) not in (int, float) or not math.isfinite(max_age_s)
                or max_age_s <= 0.0 or type(now_wall_s) not in (int, float)
                or not math.isfinite(now_wall_s)):
            raise ValueError("candidate freshness requires a finite positive age and current time")
    if expected_epoch is not None and (type(expected_epoch) is not int or expected_epoch < 0):
        raise ValueError("expected worker epoch must be a non-negative integer")

    records = list(trace_records)
    rows = list(candidate_rows)
    invalidations = [
        record for record in records
        if record.get("event") == "policy_input_epoch_invalidated"
        and type(record.get("monotonic_ns")) is int
        and type(record.get("next_worker_epoch")) is int
    ]
    latest_invalidation = max(
        invalidations, key=lambda record: record["monotonic_ns"], default=None
    )
    boundary_ns = latest_invalidation["monotonic_ns"] if latest_invalidation else None
    current_epoch = latest_invalidation.get("next_worker_epoch") if latest_invalidation else None

    decisions = {}
    traced_candidates = {}
    for record in records:
        try:
            tick = int(record["tick_started_monotonic_ns"])
        except (KeyError, TypeError, ValueError):
            continue
        if record.get("event") == "policy_feedback_decision":
            decisions[tick] = {
                "reason": record.get("reason"),
                "monotonic_ns": record.get("monotonic_ns"),
                "clock_epoch": record.get("clock_epoch"),
            }
        elif record.get("event") == "policy_candidate":
            try:
                traced_candidates[tick] = {
                    "linear_x": float(record["linear_x"]),
                    "angular_z": float(record["angular_z"]),
                    "monotonic_ns": record.get("monotonic_ns"),
                    "clock_epoch": record.get("clock_epoch"),
                }
            except (KeyError, TypeError, ValueError):
                continue

    latest_decision_tick = max(decisions, default=None)
    latest_candidate_tick = max(traced_candidates, default=None)
    if (latest_decision_tick is None or latest_candidate_tick != latest_decision_tick
            or not rows):
        return None

    # Authorization must describe the worker's latest observed output, not merely
    # any recent nonzero output. Otherwise an older nonzero candidate could survive
    # a later zero decision or epoch transition and still authorize an arm request.
    latest_decision = decisions[latest_decision_tick]
    latest_candidate = traced_candidates[latest_candidate_tick]
    latest_decision_ns = latest_decision["monotonic_ns"]
    latest_candidate_ns = latest_candidate["monotonic_ns"]
    if (type(latest_decision_ns) is not int or type(latest_candidate_ns) is not int
            or latest_decision["reason"] != "applied"):
        return None
    if (latest_decision["clock_epoch"] != latest_candidate["clock_epoch"]
            or expected_epoch is not None
            and (latest_decision["clock_epoch"] != expected_epoch
                 or latest_candidate["clock_epoch"] != expected_epoch)):
        return None
    if boundary_ns is not None and (
        latest_decision_ns <= boundary_ns
        or latest_candidate_ns <= boundary_ns
        or latest_decision["clock_epoch"] != current_epoch
        or latest_candidate["clock_epoch"] != current_epoch
    ):
        return None

    latest_row = rows[-1]
    try:
        (latest_receipt_wall, latest_created_wall, latest_linear,
         latest_angular, latest_created_ns) = latest_row
    except (TypeError, ValueError):
        return None
    if (type(latest_receipt_wall) not in (int, float)
            or type(latest_created_wall) not in (int, float)
            or type(latest_linear) not in (int, float)
            or type(latest_angular) not in (int, float)
            or type(latest_created_ns) is not int or latest_created_ns <= 0
            or not all(math.isfinite(value) for value in (
                latest_receipt_wall, latest_created_wall, latest_linear, latest_angular,
            ))
            or latest_created_ns != latest_decision_tick
            or latest_receipt_wall + 0.000002 < latest_created_wall
            or not math.isclose(
                latest_created_wall, latest_created_ns / 1_000_000_000.0,
                rel_tol=0.0, abs_tol=0.000002,
            )
            or not math.isclose(
                latest_linear, latest_candidate["linear_x"],
                rel_tol=0.0, abs_tol=1e-12,
            )
            or not math.isclose(
                latest_angular, latest_candidate["angular_z"],
                rel_tol=0.0, abs_tol=1e-12,
            )
            or latest_linear == 0.0 and latest_angular == 0.0):
        return None
    if max_age_s is not None:
        latest_receipt_age_s = now_wall_s - latest_receipt_wall
        latest_source_age_s = now_wall_s - latest_created_wall
        if (min(latest_receipt_age_s, latest_source_age_s) < -0.000002
                or max(latest_receipt_age_s, latest_source_age_s) > max_age_s):
            return None

    best = None
    for receipt_wall, created_wall, linear, angular, created_ns in rows:
        if (type(receipt_wall) not in (int, float)
                or type(created_wall) not in (int, float)
                or type(linear) not in (int, float)
                or type(angular) not in (int, float)
                or type(created_ns) is not int or created_ns <= 0
                or not math.isfinite(receipt_wall) or not math.isfinite(created_wall)
                or not math.isfinite(linear) or not math.isfinite(angular)):
            continue
        if linear == 0.0 and angular == 0.0:
            continue
        decision = decisions.get(created_ns)
        if decision is None or decision["reason"] != "applied":
            continue
        traced = traced_candidates.get(created_ns)
        if traced is None or not (
            math.isclose(linear, traced["linear_x"], rel_tol=0.0, abs_tol=1e-12)
            and math.isclose(angular, traced["angular_z"], rel_tol=0.0, abs_tol=1e-12)
        ):
            continue
        decision_epoch = decision["clock_epoch"]
        candidate_epoch = traced["clock_epoch"]
        if decision_epoch is not None and type(decision_epoch) is not int:
            continue
        if candidate_epoch is not None and type(candidate_epoch) is not int:
            continue
        if decision_epoch is not None and candidate_epoch is not None:
            if decision_epoch != candidate_epoch:
                continue
        if expected_epoch is not None and (
            decision["clock_epoch"] != expected_epoch
            or traced["clock_epoch"] != expected_epoch
        ):
            continue
        if traced.get("decision_reason") not in (None, "applied"):
            continue
        if boundary_ns is not None:
            decision_ns = decision["monotonic_ns"]
            candidate_event_ns = traced["monotonic_ns"]
            if (type(decision_ns) is not int or type(candidate_event_ns) is not int
                    or decision_ns <= boundary_ns or candidate_event_ns <= boundary_ns
                    or decision["clock_epoch"] != current_epoch
                    or traced["clock_epoch"] != current_epoch):
                continue
        decision_ns = decision["monotonic_ns"]
        candidate_event_ns = traced["monotonic_ns"]
        if (type(decision_ns) is not int or type(candidate_event_ns) is not int
                or decision_ns < created_ns or candidate_event_ns < decision_ns):
            continue
        if max_age_s is not None:
            receipt_age_s = now_wall_s - receipt_wall
            source_age_s = now_wall_s - created_wall
            if (min(receipt_age_s, source_age_s) < -0.000002
                    or max(receipt_age_s, source_age_s) > max_age_s
                    or receipt_wall + 0.000002 < created_wall
                    or not math.isclose(
                        created_wall, created_ns / 1_000_000_000.0,
                        rel_tol=0.0, abs_tol=0.000002,
                    )):
                continue
        candidate = {
            "tick_started_monotonic_ns": created_ns,
            "candidate_received_wall_s": receipt_wall,
            "candidate_created_monotonic_s": created_wall,
            "linear_x": linear,
            "angular_z": angular,
            "worker_epoch": decision["clock_epoch"],
        }
        if best is None or receipt_wall > best["candidate_received_wall_s"]:
            best = candidate
    return best


def find_acknowledged_prearm_candidate(
    trace_records: Iterable[dict],
    candidate_rows: Iterable[CandidateRow],
    *,
    barrier_id: str | None,
    acknowledged_tick: int | None,
    correlation_started_wall_s: float,
    correlation_deadline_wall_s: float,
    snapshot_completed_wall_s: float,
    max_age_s: float,
    expected_epoch: int,
) -> dict | None:
    """Correlate only a worker tick whose FIFO trace barrier is visible in time."""
    times = (
        correlation_started_wall_s,
        correlation_deadline_wall_s,
        snapshot_completed_wall_s,
    )
    if (not isinstance(barrier_id, str) or not barrier_id
            or type(acknowledged_tick) is not int or acknowledged_tick <= 0
            or type(expected_epoch) is not int or expected_epoch < 0
            or any(type(value) not in (int, float) or not math.isfinite(value)
                   for value in times)
            or correlation_deadline_wall_s < correlation_started_wall_s
            or snapshot_completed_wall_s < correlation_started_wall_s
            or snapshot_completed_wall_s > correlation_deadline_wall_s):
        return None

    records = list(trace_records)
    barrier_index = next((
        index for index in range(len(records) - 1, -1, -1)
        if records[index].get("event") == "trace_visibility_barrier"
        and records[index].get("barrier_id") == barrier_id
    ), None)
    if barrier_index is None:
        return None
    barrier = records[barrier_index]
    decision_indices = [
        index for index, record in enumerate(records)
        if record.get("event") == "policy_feedback_decision"
        and record.get("tick_started_monotonic_ns") == acknowledged_tick
    ]
    candidate_indices = [
        index for index, record in enumerate(records)
        if record.get("event") == "policy_candidate"
        and record.get("tick_started_monotonic_ns") == acknowledged_tick
    ]
    if (barrier.get("clock") != "CLOCK_MONOTONIC"
            or barrier.get("through_tick_started_monotonic_ns") != acknowledged_tick
            or not decision_indices or not candidate_indices
            or barrier_index <= max(decision_indices[-1], candidate_indices[-1])):
        return None

    candidate = find_applied_nonzero_candidate(
        records, candidate_rows, now_wall_s=snapshot_completed_wall_s,
        max_age_s=max_age_s, expected_epoch=expected_epoch,
    )
    if candidate is None or candidate["tick_started_monotonic_ns"] != acknowledged_tick:
        return None
    return candidate
