
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import pytest

from robot_aplus_rl.benchmark_archive_ingestion import _verify_archive_receipt
from robot_aplus_rl.navigation_benchmark_ledger import (
    append_attempt_event,
    read_attempt_ledger,
)
import run_navigation_benchmark as runner


def _finished_attempt(tmp_path: Path, status: str = "PASS"):
    (tmp_path / "ai/evidence").mkdir(parents=True)
    output = tmp_path / "plan"
    attempts = output / "attempts"
    run = attempts / "001-ppo-open-00"
    run.mkdir(parents=True)
    (output / "launcher_logs").mkdir()
    plan_path = output / "benchmark_plan.json"
    plan = {"plan_sha256": "a" * 64, "entries": [{"entry_id": run.name}]}
    plan_path.write_text("{}", encoding="utf-8")
    result = run / "result.json"
    result.write_text(json.dumps({"result": "PASS", "outcome": "timeout"}), encoding="utf-8")
    watchdog = run / "watchdog.jsonl"
    watchdog.write_text('{"event":"heartbeat"}\n', encoding="utf-8")
    hashes = {
        item.name: hashlib.sha256(item.read_bytes()).hexdigest()
        for item in (result, watchdog)
    }
    ledger_path = output / "attempts.jsonl"
    append_attempt_event(ledger_path, plan["plan_sha256"], run.name, "attempt_started", {})
    append_attempt_event(ledger_path, plan["plan_sha256"], run.name, "attempt_finished", {
        "result_status": status,
        "run_directory": str(run),
        "result_json_sha256": hashes["result.json"],
        "evidence_sha256": hashes,
    })
    return plan_path, plan, attempts, ledger_path, run


def test_archive_prunes_only_after_lossless_archive_receipt_is_verified(tmp_path: Path):
    plan_path, plan, attempts, ledger_path, run = _finished_attempt(tmp_path)

    receipt = runner._archive_and_prune_pass(plan_path, plan, run.name, attempts)

    archive = tmp_path / "plan" / receipt["archive_path"]
    assert not run.exists()
    assert archive.is_file()
    assert receipt["all_member_hashes_verified"] is True
    state = read_attempt_ledger(ledger_path, plan["plan_sha256"])["states"][run.name]
    assert state["finished"] is True
    assert state["archived"] is True
    runner._verify_resumable_result_files(
        read_attempt_ledger(ledger_path, plan["plan_sha256"]),
        attempts,
        tmp_path / "plan" / "launcher_logs",
    )


def test_archive_integrity_failure_is_detected_before_resume(tmp_path: Path):
    plan_path, plan, attempts, ledger_path, run = _finished_attempt(tmp_path)
    receipt = runner._archive_and_prune_pass(plan_path, plan, run.name, attempts)
    archive = tmp_path / "plan" / receipt["archive_path"]
    with archive.open("ab") as stream:
        stream.write(b"tampered")

    with pytest.raises(runner.LedgerError, match="archive"):
        runner._verify_resumable_result_files(
            read_attempt_ledger(ledger_path, plan["plan_sha256"]),
            attempts,
            tmp_path / "plan" / "launcher_logs",
        )


def test_failed_attempt_is_never_pruned(tmp_path: Path):
    plan_path, plan, attempts, _ledger_path, run = _finished_attempt(tmp_path, status="FAIL")

    with pytest.raises(ValueError, match="successful attempt"):
        runner._archive_and_prune_pass(plan_path, plan, run.name, attempts)

    assert run.is_dir()
    assert not (tmp_path / "plan" / "attempt_archives" / f"{run.name}.tar.xz").exists()


def test_archive_ingestion_verifies_full_receipt_before_restoration(tmp_path: Path):
    plan_path, plan, attempts, ledger_path, run = _finished_attempt(tmp_path)
    receipt = runner._archive_and_prune_pass(plan_path, plan, run.name, attempts)
    archive_root = tmp_path / "plan" / "attempt_archives"
    state = read_attempt_ledger(ledger_path, plan["plan_sha256"])["states"][run.name]

    _verify_archive_receipt(archive_root, plan_path, run.name, state)

    archive = archive_root / f"{run.name}.tar.xz"
    archive.write_bytes(archive.read_bytes() + b"tampered")
    with pytest.raises(ValueError, match="archive receipt identity or digest"):
        _verify_archive_receipt(archive_root, plan_path, run.name, state)
