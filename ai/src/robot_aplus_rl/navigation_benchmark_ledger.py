from __future__ import annotations

import fcntl
import json
import os
import time
from pathlib import Path
from typing import Any

from robot_aplus_rl.navigation_benchmark_plan import BenchmarkPlanError, canonical_bytes, digest


class LedgerError(BenchmarkPlanError):
    """Corrupt, conflicting, or incomplete append-only attempt ledger."""


def _boot_id() -> str:
    path = Path("/proc/sys/kernel/random/boot_id")
    return path.read_text(encoding="ascii").strip() if path.is_file() else "unavailable"


def _adoptions_by_entry(plan: dict[str, Any]) -> dict[str, dict[str, Any]]:
    rows = plan.get("adopted_prior_results", [])
    if not isinstance(rows, list):
        raise LedgerError("plan adopted_prior_results must be a list")
    result = {}
    for row in rows:
        if not isinstance(row, dict) or not isinstance(row.get("entry_id"), str):
            raise LedgerError("plan has a malformed adopted prior result")
        if row["entry_id"] in result:
            raise LedgerError(f"plan has duplicate adoption for {row['entry_id']}")
        result[row["entry_id"]] = row
    return result


def _validate_adopted_state(
    entry_id: str,
    state: dict[str, Any],
    adoption: dict[str, Any] | None,
) -> dict[str, Any]:
    event = state.get("adoption")
    payload = event.get("payload") if isinstance(event, dict) else None
    if adoption is None or payload != adoption:
        raise LedgerError(f"adopted ledger evidence does not match the frozen plan: {entry_id}")
    return payload


def read_attempt_ledger(path: Path, plan_sha256: str) -> dict[str, Any]:
    events = []
    states = {}
    previous = "0" * 64
    if path.exists():
        for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            if not line.strip():
                raise LedgerError(f"blank ledger line at {number}")
            try:
                row = json.loads(line)
            except json.JSONDecodeError as exc:
                raise LedgerError(f"invalid ledger JSON at line {number}") from exc
            recorded = row.get("event_sha256")
            body = {k: v for k, v in row.items() if k != "event_sha256"}
            if recorded != digest(body) or row.get("previous_event_sha256") != previous:
                raise LedgerError(f"ledger hash chain failure at line {number}")
            if row.get("sequence") != number or row.get("plan_sha256") != plan_sha256:
                raise LedgerError(f"ledger sequence or plan mismatch at line {number}")
            entry = row.get("entry_id")
            event = row.get("event")
            if not isinstance(entry, str) or event not in {
                "attempt_started", "attempt_finished", "evidence_adopted"
            }:
                raise LedgerError(f"invalid ledger event at line {number}")
            state = states.setdefault(entry, {
                "started": False, "finished": False, "adopted": False,
            })
            if event == "evidence_adopted":
                if state["started"] or state["finished"] or state["adopted"]:
                    raise LedgerError(f"conflicting adoption/attempt state for {entry}")
                state["adopted"] = True
                state["adoption"] = row
            elif event == "attempt_started":
                if state["started"] or state["finished"] or state["adopted"]:
                    raise LedgerError(f"duplicate or prohibited start for {entry}")
                state["started"] = True
                state["start"] = row
            else:
                if not state["started"] or state["finished"] or state["adopted"]:
                    raise LedgerError(f"invalid finish order for {entry}")
                state["finished"] = True
                state["finish"] = row
            events.append(row)
            previous = recorded
    return {"events": events, "states": states, "last_hash": previous}


def append_attempt_event(
    path: Path,
    plan_sha256: str,
    entry_id: str,
    event: str,
    payload: dict[str, Any] | None = None,
) -> dict[str, Any]:
    if event not in {"attempt_started", "attempt_finished", "evidence_adopted"}:
        raise LedgerError(f"unsupported event {event}")
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    path.touch(mode=0o600, exist_ok=True)
    fd = os.open(path, os.O_WRONLY | os.O_APPEND)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        state = read_attempt_ledger(path, plan_sha256)
        entry_state = state["states"].get(entry_id, {
            "started": False, "finished": False, "adopted": False,
        })
        if event == "evidence_adopted":
            if (entry_state["started"] or entry_state["finished"] or entry_state["adopted"]
                    or not isinstance(payload, dict) or payload.get("entry_id") != entry_id):
                raise LedgerError(f"evidence adoption must be unique and plan-bound: {entry_id}")
        elif event == "attempt_started":
            if entry_state["started"] or entry_state["finished"] or entry_state["adopted"]:
                raise LedgerError(f"automatic retry or adopted-entry execution is prohibited: {entry_id}")
        elif (not entry_state["started"] or entry_state["finished"] or entry_state["adopted"]):
            raise LedgerError(f"finish must follow exactly one start: {entry_id}")
        body = {
            "sequence": len(state["events"]) + 1,
            "event": event,
            "plan_sha256": plan_sha256,
            "entry_id": entry_id,
            "monotonic_ns": time.monotonic_ns(),
            "clock": "CLOCK_MONOTONIC",
            "boot_id": _boot_id(),
            "payload": payload or {},
            "previous_event_sha256": state["last_hash"],
        }
        row = {**body, "event_sha256": digest(body)}
        os.write(fd, canonical_bytes(row) + b"\n")
        os.fsync(fd)
        return row
    finally:
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
        finally:
            os.close(fd)


def pending_plan_entries(plan: dict, ledger: dict[str, Any]) -> list[dict]:
    expected = {entry["entry_id"] for entry in plan["entries"]}
    extra = set(ledger["states"]) - expected
    if extra:
        raise LedgerError(f"ledger has entries absent from plan: {sorted(extra)[:3]}")
    adoptions = _adoptions_by_entry(plan)
    if set(adoptions) - expected:
        raise LedgerError("plan adoption references an entry absent from its schedule")
    pending = []
    for entry in plan["entries"]:
        entry_id = entry["entry_id"]
        state = ledger["states"].get(entry_id)
        adoption = adoptions.get(entry_id)
        if state is None:
            if adoption is not None:
                raise LedgerError(f"frozen adopted result is missing its ledger event: {entry_id}")
            pending.append(entry)
            continue
        if state.get("adopted"):
            _validate_adopted_state(entry_id, state, adoption)
            continue
        if adoption is not None:
            raise LedgerError(f"adopted plan entry has an execution attempt instead: {entry_id}")
        if state["started"] and not state["finished"]:
            raise LedgerError(f"entry has an incomplete prior attempt; inspect evidence, no retry: {entry_id}")
        payload = state["finish"].get("payload", {})
        if payload.get("result_status") != "PASS":
            raise LedgerError(f"prior attempt failed; plan cannot resume automatically: {entry_id}")
    return pending


def require_complete_plan_ledger(plan: dict, ledger: dict[str, Any]) -> list[dict]:
    expected = {entry["entry_id"] for entry in plan["entries"]}
    if ledger["states"].keys() != expected:
        missing = expected - ledger["states"].keys()
        raise LedgerError(f"ledger coverage incomplete: {len(missing)} schedule entries remain")
    adoptions = _adoptions_by_entry(plan)
    if set(adoptions) - expected:
        raise LedgerError("plan adoption references an entry absent from its schedule")
    records = []
    failures = []
    for entry in plan["entries"]:
        entry_id = entry["entry_id"]
        state = ledger["states"][entry_id]
        if state.get("adopted"):
            try:
                records.append(_validate_adopted_state(entry_id, state, adoptions.get(entry_id)))
            except LedgerError:
                failures.append(entry_id)
            continue
        if (adoptions.get(entry_id) is not None or not state["started"] or not state["finished"]
                or state["finish"].get("payload", {}).get("result_status") != "PASS"):
            failures.append(entry_id)
            continue
        records.append(state["finish"].get("payload", {}))
    if failures:
        raise LedgerError(f"ledger has incomplete or failed attempts: {failures[:5]}")
    return records
