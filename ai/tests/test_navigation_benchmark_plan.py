from __future__ import annotations
import json
from pathlib import Path

import pytest

from robot_aplus_rl.navigation_benchmark_plan import (
    BenchmarkPlanError, build_schedule_entries, load_benchmark_plan,
    validate_complete_coverage, validate_runtime_nav2_params,
    verify_supersedable_prelaunch_failure, _existing_heldout, _source_file_changes,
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
