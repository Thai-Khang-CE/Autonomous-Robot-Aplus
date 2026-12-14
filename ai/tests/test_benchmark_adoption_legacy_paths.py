"""Historical path compatibility must retain exact provenance and content checks."""
from __future__ import annotations

from copy import deepcopy
import json
from pathlib import Path

import pytest

from robot_aplus_rl.navigation_benchmark_plan import (
    ADOPTION_ALLOWED_SOURCE_PATHS,
    BenchmarkPlanError,
    LEGACY_ADOPTION_SOURCE_PATHS,
    _source_file_changes,
    _validate_adopted_reference,
    digest,
    sha256_file,
)
from robot_aplus_rl.navigation_benchmark_ledger import append_attempt_event


LEGACY_PATHS = (
    "ai/scripts/ingest_stage_c_results.py",
    "ai/scripts/prepare_stage_c_benchmark.py",
    "ai/scripts/run_stage_c_benchmark.py",
    "ai/src/robot_aplus_rl/stage_c_result_ingestion.py",
    "ai/src/robot_aplus_rl/stage_c_benchmark_plan.py",
    "ai/src/robot_aplus_rl/stage_c_benchmark_ledger.py",
)


def _source(path: str, checksum: str) -> dict:
    return {
        "git_head": "historical-head", "boot_id": "historical-boot",
        "source_status_sha256": "same-status", "tracked_patch_sha256": "same-patch",
        "source_files": [{"path": path, "sha256": checksum}],
    }


@pytest.mark.parametrize("path", LEGACY_PATHS)
def test_vetted_legacy_paths_retain_original_delta_paths_and_hashes(path: str):
    before = _source(path, "a" * 64)
    after = _source(path, "b" * 64)
    originals = deepcopy((before, after))
    assert LEGACY_ADOPTION_SOURCE_PATHS[path] in ADOPTION_ALLOWED_SOURCE_PATHS
    assert _source_file_changes(before, after) == [
        {"path": path, "prior_sha256": "a" * 64, "current_sha256": "b" * 64},
    ]
    assert (before, after) == originals


@pytest.mark.parametrize("path", [
    "ai/src/robot_aplus_rl/ros_command_supervisor.py",
    "ai/scripts/verify_stage_c_navigation_prearm.py",
    "ai/scripts/other_stage_c_results.py",
    "../ai/scripts/ingest_stage_c_results.py",
    "ai/scripts/../scripts/ingest_stage_c_results.py",
    "ai/scripts/./ingest_stage_c_results.py",
    "./ai/scripts/ingest_stage_c_results.py",
    "/ai/scripts/ingest_stage_c_results.py",
    "ai//scripts/ingest_stage_c_results.py",
    "ai\\scripts\\ingest_stage_c_results.py",
    "ai/scripts/ingest_stage_c_results.py/",
    "ai/scripts/ingest_stage_c_results.py.bak",
    "ai/scripts/ingest_stage_c_results.py\x00",
])
def test_unrelated_and_nonliteral_source_paths_are_rejected(path: str):
    with pytest.raises(BenchmarkPlanError, match="ingestion-only allowlist"):
        _source_file_changes(_source(path, "a" * 64), _source(path, "b" * 64))


def test_correspondence_does_not_accept_a_different_recorded_file_set():
    path = LEGACY_PATHS[0]
    with pytest.raises(BenchmarkPlanError, match="source file set changed"):
        _source_file_changes(_source(path, "a" * 64), _source(LEGACY_ADOPTION_SOURCE_PATHS[path], "b" * 64))


@pytest.mark.parametrize("key", ["git_head", "boot_id", "source_status_sha256", "tracked_patch_sha256"])
def test_legacy_paths_do_not_override_original_source_identity_guards(key: str):
    before = _source(LEGACY_PATHS[0], "a" * 64)
    after = _source(LEGACY_PATHS[0], "b" * 64)
    after[key] = "different-runtime"
    with pytest.raises(BenchmarkPlanError, match=f"source identity differs at {key}"):
        _source_file_changes(before, after)


@pytest.fixture
def historical_adoption(tmp_path: Path):
    root = tmp_path
    prior_dir = root / "ai/evidence/prior"
    prior_dir.mkdir(parents=True)
    run = prior_dir / "run"
    run.mkdir()
    entry = {"entry_id": "001-ppo-open-00", "method": "ppo", "scenario_id": "open-00"}
    prior_source = _source(LEGACY_PATHS[0], "a" * 64)
    prior = {
        "entries": [entry], "schedule_sha256": digest([entry]),
        "source_identity": prior_source, "config_sha256": {},
        "checkpoints": {}, "runtime_plugin": {},
    }
    prior["plan_sha256"] = digest(prior)
    prior_path = prior_dir / "benchmark_plan.json"
    prior_path.write_text(json.dumps(prior), encoding="utf-8")
    result_path = run / "result.json"
    result_path.write_text(json.dumps({
        "benchmark_plan_sha256": prior["plan_sha256"], "benchmark_entry_id": entry["entry_id"],
        "source_identity": {**prior_source, "captured_monotonic_ns": 123},
    }), encoding="utf-8")
    raw = run / "sensor.csv"
    raw.write_text("sample,value\n1,2\n", encoding="utf-8")
    hashes = {p.name: sha256_file(p) for p in (result_path, raw)}
    receipt_path = prior_dir / "validation_receipt.json"
    receipt_path.write_text(json.dumps({"runs": [{
        "benchmark_entry_id": entry["entry_id"], "evidence_sha256": hashes,
        "outcome": "success", "run_directory": str(run),
    }]}), encoding="utf-8")
    aggregate_path = prior_dir / "aggregate_metrics.json"
    aggregate_path.write_text("{}", encoding="utf-8")
    ledger = prior_dir / "attempts.jsonl"
    append_attempt_event(ledger, prior["plan_sha256"], entry["entry_id"], "attempt_started")
    finish = append_attempt_event(ledger, prior["plan_sha256"], entry["entry_id"], "attempt_finished", {
        "result_json_sha256": hashes["result.json"],
    })
    current = {**prior, "source_identity": _source(LEGACY_PATHS[0], "b" * 64)}
    current["plan_sha256"] = digest({k: v for k, v in current.items() if k != "plan_sha256"})
    adoption = {
        "entry_id": entry["entry_id"], "prior_entry_id": entry["entry_id"],
        "prior_entry_sha256": digest(entry), "prior_finish_event_sha256": finish["event_sha256"],
        "prior_source_identity_sha256": digest(prior_source),
        "source_changes": _source_file_changes(prior_source, current["source_identity"]),
        "prior_plan_path": str(prior_path.relative_to(root)), "prior_plan_sha256": prior["plan_sha256"],
        "evidence_sha256": hashes, "outcome": "success",
    }
    for key, path in [("result", result_path), ("validation_receipt", receipt_path), ("aggregate_metrics", aggregate_path)]:
        adoption[key + "_path"] = str(path.relative_to(root))
        adoption[key + "_sha256"] = sha256_file(path)
    return root, current, adoption


def test_legacy_descriptor_validates_without_mutating_plan_or_descriptor(historical_adoption):
    root, plan, adoption = historical_adoption
    originals = deepcopy((plan, adoption))
    _validate_adopted_reference(plan, root, adoption)
    assert (plan, adoption) == originals


@pytest.mark.parametrize("field", ["path", "prior_sha256", "current_sha256"])
def test_tampered_recorded_source_difference_is_rejected(historical_adoption, field: str):
    root, plan, adoption = historical_adoption
    adoption["source_changes"][0][field] = (
        LEGACY_ADOPTION_SOURCE_PATHS[LEGACY_PATHS[0]] if field == "path" else "f" * 64
    )
    with pytest.raises(BenchmarkPlanError, match="source change allowlist differs from the frozen plan"):
        _validate_adopted_reference(plan, root, adoption)


def test_tampered_raw_bytes_remain_rejected_after_legacy_acceptance(historical_adoption):
    root, plan, adoption = historical_adoption
    _validate_adopted_reference(plan, root, adoption)
    raw = (root / adoption["result_path"]).parent / "sensor.csv"
    raw.write_text("sample,value\n1,999\n", encoding="utf-8")
    with pytest.raises(BenchmarkPlanError, match="adopted raw evidence changed: sensor.csv"):
        _validate_adopted_reference(plan, root, adoption)


def test_tampered_result_bytes_remain_rejected(historical_adoption):
    root, plan, adoption = historical_adoption
    with (root / adoption["result_path"]).open("a", encoding="utf-8") as stream:
        stream.write("\n")
    with pytest.raises(BenchmarkPlanError, match="adopted evidence reference changed: result_path"):
        _validate_adopted_reference(plan, root, adoption)


def test_evidence_reference_cannot_escape_evidence_root(historical_adoption):
    root, plan, adoption = historical_adoption
    adoption["result_path"] = "ai/evidence/../../outside.json"
    (root / "outside.json").write_text("{}", encoding="utf-8")
    with pytest.raises(BenchmarkPlanError, match="reference is missing or unsafe: result_path"):
        _validate_adopted_reference(plan, root, adoption)
