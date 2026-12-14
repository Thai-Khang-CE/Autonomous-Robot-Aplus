from __future__ import annotations
import hashlib
import json
from pathlib import Path

import pytest

from robot_aplus_rl.navigation_benchmark_plan import (
    BenchmarkPlanError, build_schedule_entries, load_benchmark_plan,
    validate_complete_coverage, validate_runtime_nav2_params, get_plan_entry,
    verify_supersedable_prelaunch_failure, _existing_heldout, _source_file_changes,
    _heldout_protocol_counts, _validate_schedule_pairs, _validate_split_counts,
)
from robot_aplus_rl.navigation_benchmark_ledger import (
    LedgerError, append_attempt_event, pending_plan_entries, read_attempt_ledger,
)

def _scenario(name: str, category: str, world: str) -> dict:
    return {
        "scenario_id": name, "category": category, "split": "held_out_test",
        "layout_id": f"{category}-layout-0", "scenario_seed": 4,
        "world_sha256": world, "map_yaml_sha256": "a"*64,
        "map_image_sha256": "b"*64, "timeout_sim_s": 120.0,
    }

def _plan() -> dict:
    rows=[_scenario("open-00","open","c"*64),_scenario("indoor-00","indoor","d"*64)]
    entries=build_schedule_entries(rows,{
        "ppo":{"sha256":"1"*64},"sac":{"sha256":"2"*64},
    },"3"*64)
    from robot_aplus_rl.navigation_benchmark_plan import digest
    body={"entries":entries,"schedule_sha256":digest(entries)}
    body["plan_sha256"]=digest(body)
    return body

def test_schedule_contains_one_deterministic_entry_per_scenario_and_method():
    rows=[_scenario("open-00","open","c"*64),_scenario("indoor-00","indoor","d"*64)]
    checkpoints={"ppo":{"sha256":"1"*64},"sac":{"sha256":"2"*64}}
    first=build_schedule_entries(rows,checkpoints,"3"*64)
    second=build_schedule_entries(rows,checkpoints,"3"*64)
    assert first==second
    assert len(first)==6
    assert len({row["entry_id"] for row in first})==6
    assert {(row["scenario_id"],row["method"]) for row in first}=={
        (scenario["scenario_id"],method) for scenario in rows for method in ("nav2","ppo","sac")
    }
    assert {row["checkpoint_sha256"] for row in first if row["method"]=="ppo"}=={"1"*64}
    assert {row["checkpoint_sha256"] for row in first if row["method"]=="sac"}=={"2"*64}

def test_schedule_entry_ids_are_scoped_to_namespace_and_checkpoint_identity():
    from robot_aplus_rl.navigation_benchmark_plan import digest

    rows = [_scenario("open-00", "open", "c" * 64)]
    checkpoints = {
        "ppo": {"sha256": "1" * 64},
        "sac": {"sha256": "2" * 64},
    }
    config_v4 = {"scenario_manifest": "4" * 64, "runtime_contract": "a" * 64}
    config_v5 = {"scenario_manifest": "5" * 64, "runtime_contract": "b" * 64}
    checkpoint_identity_v4 = {key: value["sha256"] for key, value in checkpoints.items()}
    checkpoint_identity_v5 = {
        **checkpoint_identity_v4,
        "sac": "6" * 64,
    }
    namespace_v4 = digest({
        "config_sha256": config_v4,
        "checkpoint_sha256": checkpoint_identity_v4,
    })
    namespace_v5 = digest({
        "config_sha256": config_v5,
        "checkpoint_sha256": checkpoint_identity_v5,
    })

    entries_v4 = build_schedule_entries(
        rows, checkpoints, "3" * 64, entry_identity_sha256=namespace_v4,
    )
    entries_v4_repeat = build_schedule_entries(
        rows, checkpoints, "3" * 64, entry_identity_sha256=namespace_v4,
    )
    entries_v5 = build_schedule_entries(
        rows, checkpoints, "3" * 64, entry_identity_sha256=namespace_v5,
    )

    assert entries_v4 == entries_v4_repeat
    assert namespace_v4 != namespace_v5
    v4_ids = {(row["scenario_id"], row["method"]): row["entry_id"] for row in entries_v4}
    v5_ids = {(row["scenario_id"], row["method"]): row["entry_id"] for row in entries_v5}
    assert v4_ids.keys() == v5_ids.keys()
    assert all(v4_ids[key] != v5_ids[key] for key in v4_ids)
    assert all(row["entry_id"].startswith(namespace_v4 + "-") for row in entries_v4)
    assert all(row["entry_id"].startswith(namespace_v5 + "-") for row in entries_v5)

    changed_checkpoints = {
        **checkpoints,
        "sac": {"sha256": "6" * 64},
    }
    baseline_default = build_schedule_entries(rows, checkpoints, "3" * 64)
    changed_checkpoint_default = build_schedule_entries(rows, changed_checkpoints, "3" * 64)
    baseline_ids = {(row["scenario_id"], row["method"]): row["entry_id"] for row in baseline_default}
    changed_ids = {
        (row["scenario_id"], row["method"]): row["entry_id"]
        for row in changed_checkpoint_default
    }
    assert all(baseline_ids[key] != changed_ids[key] for key in baseline_ids)


def test_legacy_plan_without_entry_identity_loads_and_preserves_lookup(tmp_path: Path):
    from robot_aplus_rl.navigation_benchmark_plan import digest

    legacy_entry = {
        "entry_id": "001-ppo-open-held_out_test-00-00",
        "sequence": 1,
        "scenario_id": "open-held_out_test-00-00",
        "method": "ppo",
    }
    body = {
        "schema_version": 2,
        "entries": [legacy_entry],
        "schedule_sha256": digest([legacy_entry]),
    }
    body["plan_sha256"] = digest(body)
    path = tmp_path / "legacy-plan.json"
    path.write_text(json.dumps(body), encoding="utf-8")

    loaded = load_benchmark_plan(path)

    assert "entry_identity_sha256" not in loaded
    assert loaded["entries"][0]["entry_id"] == legacy_entry["entry_id"]
    assert get_plan_entry(loaded, legacy_entry["entry_id"]) == legacy_entry


def test_new_plan_rejects_entry_id_with_mismatched_identity_prefix(tmp_path: Path):
    from robot_aplus_rl.navigation_benchmark_plan import digest

    identity = "a" * 64
    entry = build_schedule_entries(
        [_scenario("open-00", "open", "c" * 64)],
        {"ppo": {"sha256": "1" * 64}, "sac": {"sha256": "2" * 64}},
        "3" * 64,
        entry_identity_sha256=identity,
    )[0]
    body = {
        "schema_version": 2,
        "entry_identity_sha256": identity,
        "entries": [entry],
        "schedule_sha256": digest([entry]),
    }
    body["plan_sha256"] = digest(body)
    path = tmp_path / "new-plan.json"
    path.write_text(json.dumps(body), encoding="utf-8")
    assert load_benchmark_plan(path)["entry_identity_sha256"] == identity

    mismatched = dict(body)
    mismatched["entries"] = [dict(entry)]
    mismatched["entries"][0]["entry_id"] = "b" * 64 + entry["entry_id"][64:]
    mismatched["schedule_sha256"] = digest(mismatched["entries"])
    mismatched.pop("plan_sha256")
    mismatched["plan_sha256"] = digest(mismatched)
    path.write_text(json.dumps(mismatched), encoding="utf-8")

    with pytest.raises(BenchmarkPlanError, match="entry identity"):
        load_benchmark_plan(path)


def test_complete_coverage_rejects_missing_duplicate_or_mismatched_entry():
    plan=_plan(); rows=[]
    for entry in plan["entries"]:
        rows.append({"benchmark_entry_id":entry["entry_id"],"scenario_id":entry["scenario_id"],
                     "policy":entry["method"]})
    validate_complete_coverage(plan,rows)
    with pytest.raises(BenchmarkPlanError,match="missing"):
        validate_complete_coverage(plan,rows[:-1])
    with pytest.raises(BenchmarkPlanError,match="duplicate"):
        validate_complete_coverage(plan,rows+[rows[0]])
    bad=[dict(row) for row in rows]
    bad[0]["scenario_id"]="different"
    with pytest.raises(BenchmarkPlanError,match="mismatch"):
        validate_complete_coverage(plan,bad)

def test_plan_reader_rejects_tampered_hash(tmp_path:Path):
    plan=_plan()
    from robot_aplus_rl.navigation_benchmark_plan import digest
    body={k:v for k,v in plan.items() if k!="plan_sha256"}
    plan["plan_sha256"]=digest(body)
    path=tmp_path/"plan.json";path.write_text(json.dumps(plan),encoding="utf-8")
    assert load_benchmark_plan(path)["plan_sha256"]==plan["plan_sha256"]
    plan["entries"][0]["method"]="rogue"
    path.write_text(json.dumps(plan),encoding="utf-8")
    with pytest.raises(BenchmarkPlanError,match="SHA-256"):
        load_benchmark_plan(path)

def test_ledger_hash_chain_and_state_transitions_are_enforced(tmp_path:Path):
    plan=_plan(); path=tmp_path/"attempts.jsonl"; entry=plan["entries"][0]["entry_id"]
    started=append_attempt_event(path,plan["plan_sha256"],entry,"attempt_started",{"run_directory":"run"})
    assert started["sequence"]==1
    with pytest.raises(LedgerError,match="automatic retry"):
        append_attempt_event(path,plan["plan_sha256"],entry,"attempt_started")
    append_attempt_event(path,plan["plan_sha256"],entry,"attempt_finished",{"result_status":"PASS"})
    ledger=read_attempt_ledger(path,plan["plan_sha256"])
    assert len(pending_plan_entries(plan,ledger))==len(plan["entries"])-1
    lines=path.read_text().splitlines(); row=json.loads(lines[-1]);row["payload"]["result_status"]="FAIL"
    lines[-1]=json.dumps(row);path.write_text("\n".join(lines)+"\n",encoding="utf-8")
    with pytest.raises(LedgerError,match="hash chain"):
        read_attempt_ledger(path,plan["plan_sha256"])

def test_incomplete_ledger_entry_cannot_be_retried(tmp_path:Path):
    plan=_plan(); path=tmp_path/"attempts.jsonl"; entry=plan["entries"][0]["entry_id"]
    append_attempt_event(path,plan["plan_sha256"],entry,"attempt_started")
    with pytest.raises(LedgerError,match="incomplete prior attempt"):
        pending_plan_entries(plan,read_attempt_ledger(path,plan["plan_sha256"]))


def test_runtime_nav2_params_are_frozen_for_every_benchmark_method(tmp_path: Path):
    expected = tmp_path / "frozen.yaml"
    alternate = tmp_path / "alternate.yaml"
    expected.write_text("frozen: true\\n", encoding="utf-8")
    alternate.write_text("frozen: false\\n", encoding="utf-8")
    plan = {"config_paths": {"nav2_params": str(expected)}}
    validate_runtime_nav2_params(expected, plan)
    with pytest.raises(BenchmarkPlanError, match="localization/Nav2 parameters"):
        validate_runtime_nav2_params(alternate, plan)


def test_supersedable_prelaunch_failure_requires_verified_no_arm_and_no_motion(tmp_path: Path):
    import hashlib
    from robot_aplus_rl.navigation_benchmark_plan import digest
    root=tmp_path
    plan_dir=root/"ai/evidence/prior_plan"
    entry={"entry_id":"001-ppo-open-held_out_test-00-00","scenario_id":"open-held_out_test-00-00",
           "method":"ppo","split":"held_out_test"}
    entries=[entry]
    body={"entries":entries,"schedule_sha256":digest(entries)}
    body["plan_sha256"]=digest(body)
    plan_dir.mkdir(parents=True)
    plan_path=plan_dir/"benchmark_plan.json"
    plan_path.write_text(json.dumps(body),encoding="utf-8")
    run_dir=plan_dir/"attempts"/entry["entry_id"]
    run_dir.mkdir(parents=True)
    log_dir=plan_dir/"launcher_logs"
    log_dir.mkdir()
    launcher_log=log_dir/(entry["entry_id"]+".log")
    launch_error="alternate scan cadence requires an isolated Stage C validation world"
    launcher_log.write_text(launch_error,encoding="utf-8")
    (run_dir/"launch.log").write_text(launch_error,encoding="utf-8")
    (run_dir/"final_commands.csv").write_text(
        "receipt_wall,linear_x,angular_z\\n",encoding="utf-8")
    (run_dir/"simulation.cleanup.json").write_text(
        json.dumps({"remaining_live_members":[]}),encoding="utf-8")
    result={
        "result":"FAIL","scenario_id":entry["scenario_id"],
        "phase":"stage_c_validation_world_navigation_episode",
        "reason":"RuntimeError('simulation exited before readiness (1)')",
        "failure_event":{"supervisor_armed":False,"downstream_armed":False,"simulation_time_s":None},
        "observer_counts":{"clock":0,"scan":0,"odom":0,"tf":0,"watchdog":0,"ros_clock_publishers":0},
        "final_command_count":None,"nonzero_final_command_count":None,
        "nonzero_final_commands_after_stop":None,
    }
    result_path=run_dir/"result.json"
    result_path.write_text(json.dumps(result),encoding="utf-8")
    result_sha=hashlib.sha256(result_path.read_bytes()).hexdigest()
    ledger_path=plan_dir/"attempts.jsonl"
    append_attempt_event(ledger_path,body["plan_sha256"],entry["entry_id"],"attempt_started",{
        "command":["python","verify_navigation_safety.py","--benchmark-plan",
                   str(plan_path.resolve()),"--benchmark-entry-id",entry["entry_id"]]})
    append_attempt_event(ledger_path,body["plan_sha256"],entry["entry_id"],"attempt_finished",{
        "result_status":"FAIL","reason":"runner_exit_1","result_json_sha256":result_sha,
        "launcher_log":str(launcher_log.resolve()),
    })
    record=verify_supersedable_prelaunch_failure(result_path,root)
    assert record["classification"]=="prelaunch_infrastructure_failure_no_arm_no_motion"
    assert record["result_sha256"]==result_sha
    result["failure_event"]["supervisor_armed"]=True
    result_path.write_text(json.dumps(result),encoding="utf-8")
    with pytest.raises(BenchmarkPlanError,match="no-arm, no-motion"):
        verify_supersedable_prelaunch_failure(result_path,root)



def test_supersedable_launcher_import_failure_requires_frozen_prelaunch_evidence(tmp_path: Path):
    import hashlib
    from robot_aplus_rl.navigation_benchmark_plan import digest

    root = tmp_path
    plan_dir = root / "ai/evidence/prior_plan"
    plan_dir.mkdir(parents=True)
    source = root / "ai/scripts/verify_navigation_safety.py"
    source.parent.mkdir(parents=True)
    source_text = (
        "from __future__ import annotations\n"
        "from gz.msgs10.boolean_pb2 import Boolean as GazeboBoolean\n"
        "if __name__ == \"__main__\":\n"
        "    pass\n"
    )
    source.write_text(source_text, encoding="utf-8")
    entry = {
        "entry_id": "001-nav2-open-held_out_test-00-00",
        "scenario_id": "open-held_out_test-00-00",
        "method": "nav2",
        "split": "held_out_test",
    }
    body = {
        "entries": [entry],
        "schedule_sha256": digest([entry]),
        "source_identity": {
            "source_files": [{
                "path": source.relative_to(root).as_posix(),
                "sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
            }],
        },
    }
    body["plan_sha256"] = digest(body)
    plan_path = plan_dir / "benchmark_plan.json"
    plan_path.write_text(json.dumps(body), encoding="utf-8")
    launcher_dir = plan_dir / "launcher_logs"
    launcher_dir.mkdir()
    launcher_log = launcher_dir / f"{entry['entry_id']}.log"
    line_number = 2
    launcher_log.write_text(
        f'Traceback (most recent call last):\n'
        f'  File "{source}", line {line_number}, in <module>\n'
        f'    from gz.msgs10.boolean_pb2 import Boolean as GazeboBoolean\n'
        f"ModuleNotFoundError: No module named 'gz'\n",
        encoding="utf-8",
    )
    run_dir = plan_dir / "attempts" / entry["entry_id"]
    command = [
        "/venv/bin/python", str(source),
        "--output", str(run_dir.resolve()),
        "--benchmark-entry-id", entry["entry_id"],
        "--navigation-method", "nav2",
    ]
    ledger_path = plan_dir / "attempts.jsonl"
    append_attempt_event(
        ledger_path, body["plan_sha256"], entry["entry_id"],
        "attempt_started", {"command": command},
    )
    append_attempt_event(
        ledger_path, body["plan_sha256"], entry["entry_id"],
        "attempt_finished", {
            "result_status": "FAIL",
            "reason": "runner_exit_1",
            "runner_returncode": 1,
            "timed_out": False,
            "outcome": None,
            "watchdog_expirations": None,
            "result_json_sha256": None,
            "elapsed_wall_s": 0.426,
        },
    )
    record = verify_supersedable_prelaunch_failure(launcher_log, root)
    assert record["failure_kind"] == "prelaunch_import_failure"
    assert record["classification"] == "prelaunch_environment_import_failure_no_sim_no_arm_no_motion"
    assert record["attempt_finish_event_sha256"]

    launcher_log.write_text("incomplete traceback\n", encoding="utf-8")
    with pytest.raises(BenchmarkPlanError, match="does not match a specifically verified prelaunch failure"):
        verify_supersedable_prelaunch_failure(launcher_log, root)


def test_supersedable_nav2_parameter_prelaunch_failure_is_bound_to_frozen_command(tmp_path: Path):
    import hashlib
    from robot_aplus_rl.navigation_benchmark_plan import digest

    root = tmp_path
    plan_dir = root / "ai/evidence/prior_plan"
    plan_dir.mkdir(parents=True)
    prearm_source = root / "ai/scripts/verify_navigation_safety.py"
    prearm_source.parent.mkdir(parents=True)
    validation_statement = 'raise ValueError("run parameters do not match the frozen held-out entry")'
    prearm_text = "\n".join([
        "policy_max_linear_mps: float = 0.02,",
        "policy_max_angular_radps: float = 0.04,",
        "def run():",
        "    " + validation_statement,
    ]) + "\n"
    prearm_source.write_text(prearm_text, encoding="utf-8")
    runner_snapshot_dir = plan_dir / "prelaunch_source_snapshots"
    runner_snapshot_dir.mkdir()
    runner_snapshot = runner_snapshot_dir / "run_navigation_benchmark.py"
    runner_text = (
        'def _command(plan, entry, run_dir):\n'
        '    method=entry["method"]\n'
        '    if method=="nav2":\n'
        '        cmd += ["--navigation-method","nav2","--nav2-composed"]\n'
        '    else:\n'
        '        cmd += ["--policy-max-linear-mps","0.07","--policy-max-angular-radps","0.15"]\n'
    )
    runner_snapshot.write_text(runner_text, encoding="utf-8")
    entry = {
        "entry_id": "001-nav2-open-held_out_test-00-00",
        "scenario_id": "open-held_out_test-00-00",
        "method": "nav2",
        "split": "held_out_test",
    }
    body = {
        "entries": [entry],
        "schedule_sha256": digest([entry]),
        "source_identity": {
            "source_files": [
                {"path": prearm_source.relative_to(root).as_posix(),
                 "sha256": hashlib.sha256(prearm_source.read_bytes()).hexdigest()},
                {"path": "ai/scripts/run_navigation_benchmark.py",
                 "sha256": hashlib.sha256(runner_snapshot.read_bytes()).hexdigest()},
            ],
        },
    }
    body["plan_sha256"] = digest(body)
    plan_path = plan_dir / "benchmark_plan.json"
    plan_path.write_text(json.dumps(body), encoding="utf-8")
    launcher_dir = plan_dir / "launcher_logs"
    launcher_dir.mkdir()
    launcher_log = launcher_dir / f"{entry['entry_id']}.log"
    validation_line = 4
    launcher_log.write_text(
        f'Traceback (most recent call last):\n'
        f'  File "{prearm_source}", line {validation_line}, in run\n'
        f'    {validation_statement}\n'
        f'ValueError: run parameters do not match the frozen held-out entry\n',
        encoding="utf-8",
    )
    run_dir = plan_dir / "attempts" / entry["entry_id"]
    command = [
        "/venv/bin/python", str(prearm_source),
        "--output", str(run_dir.resolve()),
        "--benchmark-plan", str(plan_path.resolve()),
        "--benchmark-entry-id", entry["entry_id"],
        "--navigation-method", "nav2",
    ]
    ledger_path = plan_dir / "attempts.jsonl"
    append_attempt_event(
        ledger_path, body["plan_sha256"], entry["entry_id"],
        "attempt_started", {"command": command},
    )
    append_attempt_event(
        ledger_path, body["plan_sha256"], entry["entry_id"],
        "attempt_finished", {
            "result_status": "FAIL",
            "reason": "runner_exit_1",
            "runner_returncode": 1,
            "timed_out": False,
            "outcome": None,
            "watchdog_expirations": None,
            "result_json_sha256": None,
            "elapsed_wall_s": 1.026,
        },
    )
    record = verify_supersedable_prelaunch_failure(launcher_log, root)
    assert record["failure_kind"] == "prelaunch_parameter_mismatch"
    assert record["classification"] == "prelaunch_frozen_parameter_mismatch_no_sim_no_arm_no_motion"
    assert record["runner_source_sha256"] == hashlib.sha256(runner_snapshot.read_bytes()).hexdigest()

def test_heldout_preflight_exclusion_is_path_specific(tmp_path: Path):
    evidence=tmp_path/"ai/evidence"
    first=evidence/"old/attempt-a/result.json"
    second=evidence/"old/attempt-b/result.json"
    first.parent.mkdir(parents=True)
    second.parent.mkdir(parents=True)
    first.write_text(json.dumps({"scenario_id":"heldout-01","result":"FAIL"}),encoding="utf-8")
    second.write_text(json.dumps({"scenario_id":"heldout-01","result":"FAIL"}),encoding="utf-8")
    found=_existing_heldout(tmp_path,{"heldout-01"},{first})
    assert found==[second.relative_to(tmp_path).as_posix()]



def test_archived_synthetic_result_exclusion_requires_matching_path_and_bytes(tmp_path, monkeypatch):
    import hashlib
    from robot_aplus_rl import navigation_benchmark_plan as plan_module

    fixture = Path("ai/evidence/test-archive/pytest_tmp/result.json")
    other = Path("ai/evidence/actual-attempt/result.json")
    contents = b'{"scenario_id":"heldout-01","result":"FAIL"}'
    monkeypatch.setattr(plan_module, "_ARCHIVED_SYNTHETIC_RESULTS", {
        fixture.as_posix(): hashlib.sha256(contents).hexdigest(),
    })
    for path in (fixture, other):
        target = tmp_path / path
        target.parent.mkdir(parents=True)
        target.write_bytes(contents)
    assert _existing_heldout(tmp_path, {"heldout-01"}) == [other.as_posix()]

    (tmp_path / fixture).write_bytes(contents + b"\n")
    assert set(_existing_heldout(tmp_path, {"heldout-01"})) == {
        fixture.as_posix(), other.as_posix(),
    }


def test_evidence_adoption_is_covered_without_creating_a_new_attempt(tmp_path: Path):
    plan=_plan()
    entry=plan["entries"][0]
    adoption={
        "entry_id":entry["entry_id"],"result_sha256":"a"*64,
        "prior_plan_sha256":"b"*64,"validation_receipt_sha256":"c"*64,
    }
    plan["adopted_prior_results"]=[adoption]
    from robot_aplus_rl.navigation_benchmark_plan import digest
    body={key:value for key,value in plan.items() if key!="plan_sha256"}
    plan["plan_sha256"]=digest(body)
    path=tmp_path/"attempts.jsonl"
    append_attempt_event(path,plan["plan_sha256"],entry["entry_id"],"evidence_adopted",adoption)
    ledger=read_attempt_ledger(path,plan["plan_sha256"])
    assert len(pending_plan_entries(plan,ledger))==len(plan["entries"])-1
    with pytest.raises(LedgerError,match="adopted-entry execution"):
        append_attempt_event(path,plan["plan_sha256"],entry["entry_id"],"attempt_started",{})

    bad=dict(adoption);bad["result_sha256"]="d"*64
    plan["adopted_prior_results"]=[bad]
    with pytest.raises(LedgerError,match="does not match the frozen plan"):
        pending_plan_entries(plan,ledger)


def test_adopted_evidence_can_complete_coverage_without_fake_start_event(tmp_path: Path):
    from robot_aplus_rl.navigation_benchmark_ledger import require_complete_plan_ledger
    plan=_plan()
    entry=plan["entries"][0]
    adoption={"entry_id":entry["entry_id"],"result_sha256":"a"*64,
              "validation_receipt_sha256":"c"*64}
    plan["adopted_prior_results"]=[adoption]
    from robot_aplus_rl.navigation_benchmark_plan import digest
    body={key:value for key,value in plan.items() if key!="plan_sha256"}
    plan["plan_sha256"]=digest(body)
    path=tmp_path/"attempts.jsonl"
    append_attempt_event(path,plan["plan_sha256"],entry["entry_id"],"evidence_adopted",adoption)
    for other in plan["entries"][1:]:
        append_attempt_event(path,plan["plan_sha256"],other["entry_id"],"attempt_started",{})
        append_attempt_event(path,plan["plan_sha256"],other["entry_id"],"attempt_finished",
                             {"result_status":"PASS"})
    complete=require_complete_plan_ledger(plan,read_attempt_ledger(path,plan["plan_sha256"]))
    assert len(complete)==len(plan["entries"])
    assert complete[0]==adoption


def test_only_ingestion_governance_source_files_can_change_for_adoption():
    prior={"git_head":"head","boot_id":"boot","source_status_sha256":"status",
           "tracked_patch_sha256":"tracked","source_files":[
               {"path":"ai/scripts/ingest_navigation_results.py","sha256":"a"},
               {"path":"ai/src/robot_aplus_rl/benchmark_result_ingestion.py","sha256":"b"},
               {"path":"ai/src/robot_aplus_rl/ros_command_supervisor.py","sha256":"c"},
           ]}
    current={**prior,"source_files":[
        {"path":"ai/scripts/ingest_navigation_results.py","sha256":"d"},
        {"path":"ai/src/robot_aplus_rl/benchmark_result_ingestion.py","sha256":"e"},
        {"path":"ai/src/robot_aplus_rl/ros_command_supervisor.py","sha256":"c"},
    ]}
    changed=_source_file_changes(prior,current)
    assert {row["path"] for row in changed}=={
        "ai/scripts/ingest_navigation_results.py",
        "ai/src/robot_aplus_rl/benchmark_result_ingestion.py",
    }
    current["source_files"][2]["sha256"]="f"
    with pytest.raises(BenchmarkPlanError,match="allowlist"):
        _source_file_changes(prior,current)


def _freeze_route(row: dict, schema: str) -> dict:
    route = {"scenario_id": row["scenario_id"], "result": "PASS"}
    length = row["feasible_reference_path_m"]
    if schema == "v4":
        route.update(old_grid_reference_m=length, new_grid_reference_m=length)
    else:
        route["reference_path_m"] = length
    return route


def _write_freeze_fixture(
    root: Path, monkeypatch: pytest.MonkeyPatch, rows: list[dict], routes: list[dict],
):
    import robot_aplus_rl.navigation_benchmark_plan as plan_module

    monkeypatch.setattr(plan_module, "FREEZE", "freeze.json")
    freeze_path = root / "freeze.json"
    freeze = {
        "result": "PASS",
        "manifest_sha256": "a" * 64,
        "scenario_count": len(rows),
        "world_count": 39,
        "unchanged_scenario_identity": True,
        "reference_lengths_changed": 0,
        "routes": routes,
    }
    freeze_path.write_text(json.dumps(freeze), encoding="utf-8")
    return plan_module, freeze_path, freeze


@pytest.mark.parametrize("schema", ["v4", "v5"])
def test_freeze_routes_match_manifest_ids_and_lengths_in_either_order(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, schema: str,
):
    rows = [
        {"scenario_id": "open-validation-00-00", "feasible_reference_path_m": 3.787},
        {"scenario_id": "indoor-held_out_test-00-00", "feasible_reference_path_m": 6.25},
    ]
    routes = [_freeze_route(row, schema) for row in reversed(rows)]
    plan_module, freeze_path, freeze = _write_freeze_fixture(tmp_path, monkeypatch, rows, routes)

    actual_path, actual_freeze = plan_module._check_freeze(tmp_path, "a" * 64, rows)

    assert actual_path == freeze_path.resolve()
    assert actual_freeze == freeze


@pytest.mark.parametrize(
    "problem",
    ["unknown_scenario", "duplicate_scenario", "changed_length", "missing_length", "missing_route", "non_pass"],
)
def test_freeze_routes_fail_closed_on_identity_or_length_mismatch(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, problem: str,
):
    rows = [
        {"scenario_id": "open-validation-00-00", "feasible_reference_path_m": 3.787},
        {"scenario_id": "indoor-held_out_test-00-00", "feasible_reference_path_m": 6.25},
    ]
    routes = [_freeze_route(row, "v5") for row in rows]
    if problem == "unknown_scenario":
        routes[0]["scenario_id"] = "unlisted-scenario"
    elif problem == "duplicate_scenario":
        routes[1]["scenario_id"] = routes[0]["scenario_id"]
    elif problem == "changed_length":
        routes[0]["reference_path_m"] += 5e-10
    elif problem == "missing_length":
        routes[0].pop("reference_path_m")
    elif problem == "missing_route":
        routes.pop()
    elif problem == "non_pass":
        routes[0]["result"] = "FAIL"
    plan_module, _freeze_path, _freeze = _write_freeze_fixture(
        tmp_path, monkeypatch, rows, routes,
    )

    with pytest.raises(BenchmarkPlanError):
        plan_module._check_freeze(tmp_path, "a" * 64, rows)


@pytest.mark.parametrize("field", ["old_grid_reference_m", "new_grid_reference_m"])
def test_v4_freeze_requires_both_legacy_route_lengths_to_match_manifest(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, field: str,
):
    rows = [{"scenario_id": "open-validation-00-00", "feasible_reference_path_m": 3.787}]
    routes = [_freeze_route(rows[0], "v4")]
    routes[0][field] += 5e-10
    plan_module, _freeze_path, _freeze = _write_freeze_fixture(
        tmp_path, monkeypatch, rows, routes,
    )

    with pytest.raises(BenchmarkPlanError, match="reference length differs"):
        plan_module._check_freeze(tmp_path, "a" * 64, rows)


def test_validation_split_requires_exact_per_category_counts():
    from robot_aplus_rl.navigation_benchmark_plan import _validate_split_counts

    expected = {"open": 30, "indoor": 30, "narrow": 30}
    rows = [
        {"category": category}
        for category, count in expected.items()
        for _ in range(count)
    ]

    assert _validate_split_counts(rows, expected, "validation") == expected

    skewed = [dict(row) for row in rows]
    skewed[0]["category"] = "indoor"
    with pytest.raises(BenchmarkPlanError, match="validation category counts differ"):
        _validate_split_counts(skewed, expected, "validation")


def _make_asset_coverage_fixture(root: Path) -> tuple[list[dict], dict[str, dict]]:
    rows = []
    layouts = {}
    asset_definitions = {
        "world_file": ("world_sha256", "world.sdf"),
        "map_yaml": ("map_yaml_sha256", "map.yaml"),
        "map_image": ("map_image_sha256", "map.pgm"),
    }
    for split in ("held_out_test", "validation"):
        layout_id = f"{split}-layout"
        layout = {"layout_id": layout_id, "split": split}
        for field, (hash_field, filename) in asset_definitions.items():
            reference = f"worlds/{split}/{filename}"
            content = f"{split}:{field}".encode("utf-8")
            asset_path = root / "src/robot_aplus_simulation" / reference
            asset_path.parent.mkdir(parents=True, exist_ok=True)
            asset_path.write_bytes(content)
            layout[field] = reference
            layout[hash_field] = hashlib.sha256(content).hexdigest()
        layouts[layout_id] = layout
        rows.append({
            "scenario_id": f"{split}-scenario",
            "split": split,
            "layout_id": layout_id,
            "world_file": layout["world_file"],
            "world_sha256": layout["world_sha256"],
            "map_yaml": layout["map_yaml"],
            "map_yaml_sha256": layout["map_yaml_sha256"],
            "feasible_reference_path_m": 1.0,
        })
    return rows, layouts


@pytest.mark.parametrize(
    ("asset_field", "error_label"),
    [("world_file", "world_file"), ("map_yaml", "map_yaml"), ("map_image", "map_image")],
)
def test_asset_hash_verification_covers_validation_and_heldout_assets(
    tmp_path: Path, asset_field: str, error_label: str,
):
    from robot_aplus_rl.navigation_benchmark_plan import _check_assets

    rows, layouts = _make_asset_coverage_fixture(tmp_path)
    _check_assets(tmp_path, rows, layouts)

    validation_layout = layouts["validation-layout"]
    tampered_asset = tmp_path / "src/robot_aplus_simulation" / validation_layout[asset_field]
    tampered_asset.write_bytes(b"changed after manifest freeze")
    with pytest.raises(BenchmarkPlanError, match=f"asset hash mismatch: {error_label}"):
        _check_assets(tmp_path, rows, layouts)


@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
def test_asset_verification_rejects_nonfinite_reference_length(tmp_path: Path, value: float):
    from robot_aplus_rl.navigation_benchmark_plan import _check_assets

    rows, layouts = _make_asset_coverage_fixture(tmp_path)
    rows[0]["feasible_reference_path_m"] = value

    with pytest.raises(BenchmarkPlanError, match="lacks a feasible reference route"):
        _check_assets(tmp_path, rows, layouts)


@pytest.mark.parametrize("open_count", [99, 100])
def test_heldout_schedule_matches_declared_category_counts(open_count):
    counts = {"open": open_count, "indoor": 100, "narrow": 100}
    spec = {"categories": counts, "total_scenarios": sum(counts.values())}
    scenarios = [_scenario(f"{category}-{index}", category, str(index % 10) * 64)
                 for category, count in counts.items() for index in range(count)]
    assert _validate_split_counts(scenarios, _heldout_protocol_counts(spec), "held-out") == counts
    entries = build_schedule_entries(scenarios, {}, "3" * 64)
    assert len(entries) == spec["total_scenarios"] * 3
    _validate_schedule_pairs(entries, scenarios)
    invalid = [*entries[:-1], dict(entries[0], entry_id=entries[-1]["entry_id"])]
    with pytest.raises(BenchmarkPlanError, match="one unique entry"):
        _validate_schedule_pairs(invalid, scenarios)
    with pytest.raises(BenchmarkPlanError, match="inconsistent"):
        _heldout_protocol_counts(dict(spec, total_scenarios=298))


def test_policy_only_schedule_pairs_use_distinct_identity_and_verified_policy_inputs():
    from robot_aplus_rl.navigation_benchmark_plan import POLICY_METHODS

    scenarios = [_scenario("open-00", "open", "c" * 64), _scenario("indoor-00", "indoor", "d" * 64)]
    checkpoints = {"ppo": {"sha256": "1" * 64}, "sac": {"sha256": "2" * 64}}
    common = build_schedule_entries(scenarios, checkpoints, "3" * 64, entry_identity_sha256="e" * 64)
    policy = build_schedule_entries(
        scenarios, checkpoints, None, entry_identity_sha256="e" * 64, methods=POLICY_METHODS,
    )

    _validate_schedule_pairs(policy, scenarios, methods=POLICY_METHODS)
    assert [entry["sequence"] for entry in policy] == [1, 2, 3, 4]
    assert all(entry["method_config_sha256"] == checkpoints[entry["method"]]["sha256"]
               for entry in policy)
    assert {entry["entry_id"] for entry in common}.isdisjoint(entry["entry_id"] for entry in policy)
    with pytest.raises(BenchmarkPlanError, match="one unique entry"):
        _validate_schedule_pairs(common, scenarios, methods=POLICY_METHODS)
    with pytest.raises(BenchmarkPlanError, match="both checkpoint hashes"):
        build_schedule_entries(scenarios, {"ppo": checkpoints["ppo"]}, None, methods=POLICY_METHODS)
    with pytest.raises(BenchmarkPlanError, match="no Nav2 hash"):
        build_schedule_entries(scenarios, checkpoints, "3" * 64, methods=POLICY_METHODS)


def test_approved_policy_only_protocol_prepares_and_loads_a_matched_plan(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from robot_aplus_rl import navigation_benchmark_plan as plan_module

    scenario = _scenario("open-00", "open", "c" * 64)
    spec = {"methods": ["PPO", "SAC"], "held_out_test_scenario_list_sha256": "a" * 64}
    methods = plan_module._protocol_methods(spec)
    checked = {
        "manifest": {"layouts": [{"layout_id": scenario["layout_id"], "map_image_sha256": "d" * 64}]},
        "held": [scenario],
        "methods": methods,
        "protocol": {"protocol_status": "user_authorized_working_protocol", "benchmark": spec,
                     "motion_authorization": {"physical_hardware": False, "granted_by_user": True}},
        "source_identity": {key: "e" * 64 for key in (
            "git_head", "working_tree_source_sha256", "dirty_patch_sha256", "source_status_sha256",
            "tracked_patch_sha256",
        )},
        "checkpoints": {method: {"sha256": value * 64}
                        for method, value in (("ppo", "1"), ("sac", "2"))},
        "hashes": {"nav2_params": "3" * 64, "scenario_manifest": "a" * 64,
                   "watchdog_plugin": "4" * 64, "freeze_verification": "5" * 64},
        "paths": {},
        "freeze_path": "/fixture/freeze.json",
        "freeze": {"result": "PASS"},
        "plugin": "/fixture/watchdog.so",
        "validation_count": 90,
        "category_counts": {"open": 1},
        "world_counts": {"open": 1},
    }
    monkeypatch.setattr(plan_module, "_verify_config", lambda *_: checked)
    monkeypatch.setattr(plan_module, "_existing_heldout", lambda *args, **kwargs: [])
    monkeypatch.setattr(plan_module, "_prior_attempts_without_results", lambda *args: [])
    monkeypatch.setattr(plan_module.subprocess, "run", lambda *args, **kwargs:
                        SimpleNamespace(stdout="not launched", returncode=0))
    out = tmp_path / "ai/evidence/plan"
    written = plan_module.prepare_navigation_benchmark_plan(tmp_path, out, tmp_path / "watchdog.so")

    loaded = plan_module.load_benchmark_plan(out / "benchmark_plan.json")

    assert loaded == written
    assert loaded["methods"] == ["ppo", "sac"]
    assert {entry["method"] for entry in loaded["entries"]} == {"ppo", "sac"}
    assert all(entry["entry_id"].startswith(loaded["entry_identity_sha256"] + "-")
               for entry in loaded["entries"])
    tampered = {**loaded, "entries": [loaded["entries"][0]]}
    tampered["schedule_sha256"] = plan_module.digest(tampered["entries"])
    tampered["plan_sha256"] = plan_module.digest({k: v for k, v in tampered.items() if k != "plan_sha256"})
    path = tmp_path / "partial.json"
    path.write_text(json.dumps(tampered))
    with pytest.raises(BenchmarkPlanError, match="one unique entry"):
        plan_module.load_benchmark_plan(path)


@pytest.mark.parametrize("change", ["remove_pair", "change_checkpoint", "change_map", "omit_methods"])
def test_frozen_policy_schedule_rejects_rehashed_but_different_entries(tmp_path, change):
    from robot_aplus_rl import navigation_benchmark_plan as plan_module

    scenarios = [dict(_scenario(f"{category}-00", category, char * 64), split="held_out_test")
                 for category, char in (("open", "a"), ("indoor", "b"), ("narrow", "c"))]
    layouts = [{"layout_id": item["layout_id"], "map_image_sha256": "d" * 64} for item in scenarios]
    manifest = tmp_path / "manifest.json"
    manifest.write_text(json.dumps({"scenarios": scenarios, "layouts": layouts}))
    protocol = tmp_path / "protocol.json"
    roster_hash = plan_module.digest(scenarios)
    protocol.write_text(json.dumps({"benchmark": {
        "methods": ["PPO", "SAC"],
        "scenario_manifest_sha256": plan_module.sha256_file(manifest),
        "held_out_test_scenario_list_sha256": roster_hash,
        "held_out_test": {"total_scenarios": 3, "categories": {"open": 1, "indoor": 1, "narrow": 1}},
    }}))
    checkpoints = {method: {"sha256": char * 64} for method, char in (("ppo", "1"), ("sac", "2"))}
    source = {key: "e" * 64 for key in ("git_head", "working_tree_source_sha256", "dirty_patch_sha256",
                                       "source_status_sha256", "tracked_patch_sha256")}
    hashes = {"scenario_manifest": plan_module.sha256_file(manifest), "protocol": plan_module.sha256_file(protocol)}
    namespace = plan_module._entry_namespace(hashes, source, checkpoints)
    entries = plan_module.build_schedule_entries(
        scenarios, checkpoints, None,
        {row["layout_id"]: row["map_image_sha256"] for row in layouts},
        entry_identity_sha256=namespace, methods=plan_module.POLICY_METHODS,
    )
    plan = {
        "workspace_root": str(tmp_path), "methods": ["ppo", "sac"],
        "config_paths": {"scenario_manifest": str(manifest), "protocol": str(protocol)},
        "config_sha256": hashes, "source_identity": source, "checkpoints": checkpoints,
        "held_out_test_scenario_list_sha256": roster_hash, "entries": entries,
        "entry_identity_sha256": plan_module._schedule_namespace(namespace, plan_module.POLICY_METHODS),
    }
    plan_module._validate_policy_schedule_against_frozen_inputs(plan, json.loads(protocol.read_text())["benchmark"])
    if change == "remove_pair":
        plan["entries"] = entries[2:]
    elif change == "omit_methods":
        plan.pop("methods")
        plan["entries"] = entries[2:]
    elif change == "change_checkpoint":
        entries[0]["checkpoint_sha256"] = "0" * 64
    else:
        entries[0]["map_image_sha256"] = "0" * 64
    plan["schedule_sha256"] = plan_module.digest(plan["entries"])
    plan["plan_sha256"] = plan_module.digest(plan)
    path = tmp_path / "plan.json"
    path.write_text(json.dumps(plan))
    loaded = plan_module.load_benchmark_plan(path)
    message = ("plan methods differ from the frozen protocol" if change == "omit_methods"
               else "policy schedule differs from the frozen manifest")
    with pytest.raises(BenchmarkPlanError, match=message):
        plan_module.validate_plan_current(loaded, tmp_path, compare_source=False)


def test_unfinished_local_plan_attempt_without_result_is_visible_to_preparation(tmp_path):
    from robot_aplus_rl.navigation_benchmark_plan import _prior_attempts_without_results, digest

    folder = tmp_path / "ai/evidence/prior"
    folder.mkdir(parents=True)
    entry = {"entry_id": "entry-1", "scenario_id": "held-01"}
    entries = [entry]
    plan = {
        "workspace_root": str(tmp_path), "entries": entries, "schedule_sha256": digest(entries),
    }
    plan["plan_sha256"] = digest(plan)
    (folder / "benchmark_plan.json").write_text(json.dumps(plan))
    append_attempt_event(folder / "attempts.jsonl", plan["plan_sha256"],
                         "entry-1", "attempt_started")

    assert _prior_attempts_without_results(tmp_path, {"held-01"}, set()) == [
        "ai/evidence/prior/attempts.jsonl#entry-1"
    ]
    assert _prior_attempts_without_results(tmp_path, {"unrelated"}, set()) == []
    result = folder / "attempts/entry-1/result.json"
    result.parent.mkdir(parents=True)
    result.write_text('{"scenario_id":"held-01"}')
    assert _prior_attempts_without_results(tmp_path, {"held-01"}, set()) == []
    assert _existing_heldout(tmp_path, {"held-01"}) == [
        "ai/evidence/prior/attempts/entry-1/result.json"
    ]
