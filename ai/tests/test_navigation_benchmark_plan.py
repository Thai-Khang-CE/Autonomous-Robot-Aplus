from __future__ import annotations
import hashlib
import json
from pathlib import Path

import pytest

from robot_aplus_rl.navigation_benchmark_plan import (
    BenchmarkPlanError, build_schedule_entries, load_benchmark_plan,
    validate_complete_coverage, validate_runtime_nav2_params, get_plan_entry,
    verify_supersedable_prelaunch_failure, _existing_heldout, _source_file_changes,
    verify_supersedable_runtime_failure, _heldout_protocol_counts,
    _validate_schedule_pairs, _validate_split_counts,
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



def test_schedule_entry_identity_can_be_reused_across_source_scoped_plan_ids():
    from robot_aplus_rl.navigation_benchmark_plan import _same_schedule_entry_except_source_scoped_id

    prior = {
        "entry_id": "old-namespace-001-ppo-open-00",
        "sequence": 1,
        "scenario_id": "open-00",
        "method": "ppo",
        "checkpoint_sha256": "a" * 64,
        "world_sha256": "b" * 64,
    }
    current = {**prior, "entry_id": "new-namespace-001-ppo-open-00"}

    assert _same_schedule_entry_except_source_scoped_id(prior, current)
    assert not _same_schedule_entry_except_source_scoped_id(
        prior, {**current, "checkpoint_sha256": "c" * 64}
    )
    assert not _same_schedule_entry_except_source_scoped_id(
        prior, {**current, "scenario_id": "indoor-00"}
    )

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


def test_runtime_policy_params_use_amcl_only_profile_without_nav2_controller_file(tmp_path: Path):
    expected = tmp_path / "amcl.yaml"
    alternate = tmp_path / "nav2.yaml"
    expected.write_text("amcl: {}\n", encoding="utf-8")
    alternate.write_text("controller_server: {}\n", encoding="utf-8")
    plan = {"methods": ["ppo", "sac"], "config_paths": {"localization_params": str(expected)}}
    validate_runtime_nav2_params(expected, plan)
    with pytest.raises(BenchmarkPlanError, match="AMCL localization parameters"):
        validate_runtime_nav2_params(alternate, plan)


def test_common_benchmark_still_binds_full_nav2_parameters(tmp_path: Path):
    expected = tmp_path / "nav2.yaml"
    alternate = tmp_path / "other.yaml"
    expected.write_text("frozen: true\n", encoding="utf-8")
    alternate.write_text("frozen: false\n", encoding="utf-8")
    plan = {"config_paths": {"nav2_params": str(expected)}}
    validate_runtime_nav2_params(expected, plan)
    with pytest.raises(BenchmarkPlanError, match="Nav2 localization/controller parameters"):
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


def test_supersedable_frozen_watchdog_path_rejection_is_exact_and_outcome_free(tmp_path: Path):
    from robot_aplus_rl.navigation_benchmark_plan import digest, sha256_file

    root = tmp_path
    plan_dir = root / "ai/evidence/prior_plan"
    plan_dir.mkdir(parents=True)
    frozen_plugin = root / "runtime/frozen/libcommand_watchdog.so"
    loaded_plugin = root / "runtime/overlay/libcommand_watchdog.so"
    frozen_plugin.parent.mkdir(parents=True)
    loaded_plugin.parent.mkdir(parents=True)
    frozen_plugin.write_bytes(b"same qualified watchdog binary")
    loaded_plugin.write_bytes(frozen_plugin.read_bytes())
    plugin_sha = sha256_file(frozen_plugin)
    source_identity = {
        "clock": "CLOCK_MONOTONIC", "boot_id": "boot-test", "captured_monotonic_ns": 100,
        "capture_phase": "before_simulator_launch", "git_head": "a" * 40,
        "source_files": [], "source_file_count": 0,
    }
    entry_id = "b" * 64 + "-008-sac-indoor-held_out_test-00-02"
    entry = {
        "entry_id": entry_id, "scenario_id": "indoor-held_out_test-00-02",
        "method": "sac", "split": "held_out_test",
    }
    entries = [entry]
    body = {
        "entries": entries, "schedule_sha256": digest(entries),
        "source_identity": source_identity,
        "runtime_plugin": {"path": str(frozen_plugin.resolve()), "sha256": plugin_sha},
    }
    body["plan_sha256"] = digest(body)
    plan_path = plan_dir / "benchmark_plan.json"
    plan_path.write_text(json.dumps(body), encoding="utf-8")
    run_dir = plan_dir / "attempts" / entry_id
    run_dir.mkdir(parents=True)
    log_dir = plan_dir / "launcher_logs"
    log_dir.mkdir()
    launcher_log = log_dir / f"{entry_id}.log"
    launcher_log.write_text(
        "ValueError: loaded watchdog does not match the frozen benchmark plugin\n",
        encoding="utf-8",
    )
    result_path = run_dir / "result.json"
    result_path.write_text(json.dumps({
        "result": "FAIL", "scenario_id": entry["scenario_id"], "episode": None,
        "phase": "stage_c_validation_world_navigation_episode",
        "reason": "ValueError('loaded watchdog does not match the frozen benchmark plugin')",
        "source_identity": source_identity,
        "failure_event": {
            "reason": "ValueError('loaded watchdog does not match the frozen benchmark plugin')",
            "supervisor_armed": False, "downstream_armed": False,
            "simulation_time_s": 1.2, "readiness_evaluation": {"failures": []},
        },
        "observer_counts": {
            "clock": 20, "scan": 4, "odom": 4, "tf": 4, "watchdog": 4,
            "ros_clock_publishers": 1, "nav2_commands": 0,
            "nav2_command_rejections": 0, "freshness_failures": [],
        },
    }), encoding="utf-8")
    headers = {
        "policy_candidates.csv": "receipt_wall,created_monotonic_s,linear_x,angular_z,created_monotonic_ns\n",
        "final_commands.csv": "receipt_wall,linear_x,angular_z\n",
        "nav2_commands.csv": "receipt_monotonic_s,sequence,source_sim_ns,current_sim_s,linear_x,angular_z,decision,reason\n",
        "episode_trajectory.csv": (
            "receipt_monotonic_s,simulation_time_s,gt_x_m,gt_y_m,gt_yaw_rad,odom_linear_mps,"
            "odom_angular_radps,goal_distance_m,goal_hold_sim_s,path_length_m,outcome,odom_row_index,"
            "odom_receipt_monotonic_s,odom_simulation_time_s,odom_offset_sim_s,"
            "odom_interval_is_stopped,odom_interval_sample_count,odom_coverage_sim_time_s\n"
        ),
    }
    for name, header in headers.items():
        (run_dir / name).write_text(header, encoding="utf-8")
    (run_dir / "odometry_samples.csv").write_text(
        "receipt_wall,odometry_sim_time_s,x,y,yaw,linear_mps,angular_radps\n"
        "1.0,0.02,0,0,0,0,0\n1.1,0.04,0,0,0,0,0\n",
        encoding="utf-8",
    )
    watchdog_path = run_dir / "watchdog.jsonl"
    watchdog_path.write_text(
        json.dumps({"event": "configure", "pid": 580, "state": "configured_pending"}) + "\n"
        + json.dumps({"event": "qualification_mode", "pid": 580, "state": "benchmark_navigation"}) + "\n",
        encoding="utf-8",
    )
    for name in ("simulation.cleanup.json", "worker.cleanup.json"):
        (run_dir / name).write_text(json.dumps({"remaining_live_members": []}), encoding="utf-8")
    loaded_path = run_dir / "loaded_plugin_identity.json"
    loaded_path.write_text(json.dumps({
        "mapped_library_path": str(loaded_plugin.resolve()),
        "mapped_library_sha256": plugin_sha,
        "expected_library_sha256": plugin_sha,
        "ready_event": {
            "pid": 580, "configured": True, "benchmark_navigation": True,
            "motion_qualification": False, "navigation_qualification": False,
        },
        "process_identity": {"pid": 580, "argv": ["gz sim -r test.sdf"]},
        "matching_maps_lines": [{"path": str(loaded_plugin.resolve())}],
    }), encoding="utf-8")
    ledger_path = plan_dir / "attempts.jsonl"
    command = [
        "python", "verify_navigation_safety.py", "--benchmark-plan", str(plan_path.resolve()),
        "--benchmark-entry-id", entry_id, "--scenario-id", entry["scenario_id"],
        "--algorithm", "sac",
    ]
    append_attempt_event(ledger_path, body["plan_sha256"], entry_id, "attempt_started", {
        "command": command,
    })
    result_sha = sha256_file(result_path)
    log_sha = sha256_file(launcher_log)
    watchdog_sha = sha256_file(watchdog_path)
    append_attempt_event(ledger_path, body["plan_sha256"], entry_id, "attempt_finished", {
        "result_status": "FAIL", "runner_result_status": "FAIL", "reason": "runner_exit_1",
        "runner_returncode": 1, "timed_out": False, "outcome": None,
        "result_json_sha256": result_sha, "run_directory": str(run_dir.resolve()),
        "launcher_log": str(launcher_log.resolve()), "launcher_log_sha256": log_sha,
        "watchdog_expirations": 0, "watchdog_jsonl_sha256": watchdog_sha,
    })

    record = verify_supersedable_runtime_failure(result_path, root)
    assert record["classification"] == "prearm_frozen_watchdog_path_mismatch_no_navigation_outcome"
    assert record["plugin_sha256"] == plugin_sha
    assert record["result_sha256"] == result_sha
    assert record["watchdog_expirations"] == 0

    loaded = json.loads(loaded_path.read_text(encoding="utf-8"))
    loaded["mapped_library_sha256"] = "0" * 64
    loaded_path.write_text(json.dumps(loaded), encoding="utf-8")
    with pytest.raises(BenchmarkPlanError, match="frozen binary/path mismatch"):
        verify_supersedable_runtime_failure(result_path, root)



@pytest.mark.parametrize(
    ("method", "method_flag", "command_method", "is_valid"),
    [
        ("nav2", "--navigation-method", "nav2", True),
        ("sac", "--algorithm", "sac", True),
        ("sac", "--algorithm", "ppo", False),
    ],
)
def test_supersedable_launcher_import_failure_requires_frozen_prelaunch_evidence(
    tmp_path: Path, method: str, method_flag: str, command_method: str, is_valid: bool,
):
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
    entry_id = f"001-{method}-open-held_out_test-00-00"
    checkpoint_sha = "1" * 64
    entry = {
        "entry_id": entry_id,
        "scenario_id": "open-held_out_test-00-00",
        "method": method,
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
    if method != "nav2":
        entry["checkpoint_sha256"] = checkpoint_sha
        body["checkpoints"] = {
            method: {"path": "/models/frozen.zip", "sha256": checkpoint_sha},
        }
        body["schedule_sha256"] = digest([entry])
    body["plan_sha256"] = digest(body)
    plan_path = plan_dir / "benchmark_plan.json"
    plan_path.write_text(json.dumps(body), encoding="utf-8")
    launcher_dir = plan_dir / "launcher_logs"
    launcher_dir.mkdir()
    launcher_log = launcher_dir / f"{entry_id}.log"
    import_line = 2
    launcher_log.write_text(
        f'Traceback (most recent call last):\n'
        f'  File "{source}", line {import_line}, in <module>\n'
        f'    from gz.msgs10.boolean_pb2 import Boolean as GazeboBoolean\n'
        f"ModuleNotFoundError: No module named 'gz'\n",
        encoding="utf-8",
    )
    run_dir = plan_dir / "attempts" / entry_id
    command = [
        "/venv/bin/python", str(source),
        "--output", str(run_dir.resolve()),
        "--benchmark-plan", str(plan_path.resolve()),
        "--scenario-id", entry["scenario_id"],
        "--benchmark-entry-id", entry_id,
        method_flag, command_method,
    ]
    if method != "nav2":
        command.extend(["--checkpoint", "/models/frozen.zip", "--expected-sha256", checkpoint_sha])
    ledger_path = plan_dir / "attempts.jsonl"
    append_attempt_event(
        ledger_path, body["plan_sha256"], entry_id,
        "attempt_started", {"command": command},
    )
    append_attempt_event(
        ledger_path, body["plan_sha256"], entry_id,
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
    if is_valid:
        record = verify_supersedable_prelaunch_failure(launcher_log, root)
        assert record["failure_kind"] == "prelaunch_import_failure"
        assert record["classification"] == "prelaunch_environment_import_failure_no_sim_no_arm_no_motion"
        assert record["method"] == method
        assert record["attempt_finish_event_sha256"]
    else:
        with pytest.raises(BenchmarkPlanError, match="differs from the recorded frozen entry"):
            verify_supersedable_prelaunch_failure(launcher_log, root)

    launcher_log.write_text("incomplete traceback\n", encoding="utf-8")
    with pytest.raises(BenchmarkPlanError, match="does not match a specifically verified prelaunch failure"):
        verify_supersedable_prelaunch_failure(launcher_log, root)

def test_supersedable_policy_package_import_failure_is_bound_to_frozen_command(tmp_path: Path):
    import hashlib
    from robot_aplus_rl.navigation_benchmark_ledger import append_attempt_event
    from robot_aplus_rl.navigation_benchmark_plan import (
        digest,
        verify_supersedable_prelaunch_failure,
    )

    root = tmp_path
    plan_dir = root / "ai/evidence/prior_plan"
    plan_dir.mkdir(parents=True)
    source = root / "ai/scripts/verify_navigation_safety.py"
    source.parent.mkdir(parents=True)
    source_text = (
        "from __future__ import annotations\n"
        "from robot_aplus_rl.command_owner_identity import (\n"
        "    publisher_gid,\n"
        ")\n"
        "if __name__ == \"__main__\":\n"
        "    pass\n"
    )
    source.write_text(source_text, encoding="utf-8")
    entry = {
        "entry_id": "008-sac-indoor-held_out_test-00-02",
        "scenario_id": "indoor-held_out_test-00-02",
        "method": "sac",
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
    launcher_log.write_text(
        f'Traceback (most recent call last):\n'
        f'  File "{source}", line 2, in <module>\n'
        f'    from robot_aplus_rl.command_owner_identity import (\n'
        f"ModuleNotFoundError: No module named 'robot_aplus_rl'\n",
        encoding="utf-8",
    )
    run_dir = plan_dir / "attempts" / entry["entry_id"]
    run_dir.mkdir(parents=True)
    command = [
        "/venv/bin/python", str(source),
        "--output", str(run_dir.resolve()),
        "--benchmark-plan", str(plan_path.resolve()),
        "--benchmark-entry-id", entry["entry_id"],
        "--algorithm", "sac",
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
            "elapsed_wall_s": 1.13,
        },
    )

    record = verify_supersedable_prelaunch_failure(launcher_log, root)
    assert record["failure_kind"] == "prelaunch_policy_import_failure"
    assert record["classification"] == "prelaunch_environment_import_failure_no_sim_no_arm_no_motion"
    assert record["method"] == "sac"
    assert record["attempt_finish_event_sha256"]

    (run_dir / "result.json").write_text("{}", encoding="utf-8")
    with pytest.raises(BenchmarkPlanError, match="runtime evidence"):
        verify_supersedable_prelaunch_failure(launcher_log, root)


def test_supersedable_stamped_bridge_prelaunch_failure_is_exact_and_no_motion(tmp_path: Path):
    import hashlib
    from robot_aplus_rl.navigation_benchmark_ledger import append_attempt_event
    from robot_aplus_rl.navigation_benchmark_plan import (
        digest,
        verify_supersedable_prelaunch_failure,
    )

    root = tmp_path
    plan_dir = root / "ai/evidence/prior_plan"
    plan_dir.mkdir(parents=True)
    source = root / "ai/scripts/verify_navigation_safety.py"
    source.parent.mkdir(parents=True)
    source.write_text(
        "def verify_stamped_command_bridge(share, root):\n"
        '    raise ValueError("installed stamped command bridge differs from the source configuration")\n'
        "def run():\n"
        '    "sha256": verify_stamped_command_bridge(share, REPOSITORY_ROOT),\n'
        "    command = [\n"
        '        "ros2", "launch", "robot_aplus_simulation",\n'
        "    ]\n"
        'if __name__ == "__main__":\n'
        "    run()\n",
        encoding="utf-8",
    )
    bridge = root / "src/robot_aplus_simulation/config/bridge_policy_stamped_command.yaml"
    bridge.parent.mkdir(parents=True)
    bridge.write_text("- ros_topic_name: /cmd_vel\n", encoding="utf-8")
    source_identity = {
        "capture_phase": "before_simulator_launch",
        "source_files": [
            {"path": source.relative_to(root).as_posix(),
             "sha256": hashlib.sha256(source.read_bytes()).hexdigest()},
            {"path": bridge.relative_to(root).as_posix(),
             "sha256": hashlib.sha256(bridge.read_bytes()).hexdigest()},
        ],
    }
    entry = {
        "entry_id": "008-sac-indoor-held_out_test-00-02",
        "scenario_id": "indoor-held_out_test-00-02",
        "method": "sac",
        "split": "held_out_test",
        "checkpoint_sha256": "a" * 64,
    }
    body = {
        "entries": [entry],
        "schedule_sha256": digest([entry]),
        "source_identity": source_identity,
    }
    body["plan_sha256"] = digest(body)
    plan_path = plan_dir / "benchmark_plan.json"
    plan_path.write_text(json.dumps(body), encoding="utf-8")
    launcher_dir = plan_dir / "launcher_logs"
    launcher_dir.mkdir()
    run_dir = plan_dir / "attempts" / entry["entry_id"]
    run_dir.mkdir(parents=True)
    (run_dir / "source_identity.json").write_text(
        json.dumps({**source_identity, "captured_monotonic_ns": 123}), encoding="utf-8"
    )
    call_line = next(i for i, line in enumerate(source.read_text().splitlines(), 1)
                     if '"sha256": verify_stamped_command_bridge' in line)
    guard_line = next(i for i, line in enumerate(source.read_text().splitlines(), 1)
                      if "installed stamped command bridge differs" in line)
    launcher_log = launcher_dir / f"{entry['entry_id']}.log"
    launcher_log.write_text(
        "Traceback (most recent call last):\n"
        f'  File "{source}", line {call_line}, in run\n'
        f'  File "{source}", line {guard_line}, in verify_stamped_command_bridge\n'
        'ValueError: installed stamped command bridge differs from the source configuration\n',
        encoding="utf-8",
    )
    command = [
        "/venv/bin/python", str(source),
        "--output", str(run_dir.resolve()),
        "--benchmark-plan", str(plan_path.resolve()),
        "--benchmark-entry-id", entry["entry_id"],
        "--algorithm", "sac",
        "--expected-sha256", entry["checkpoint_sha256"],
    ]
    ledger_path = plan_dir / "attempts.jsonl"
    append_attempt_event(ledger_path, body["plan_sha256"], entry["entry_id"],
                         "attempt_started", {"command": command})
    append_attempt_event(ledger_path, body["plan_sha256"], entry["entry_id"],
                         "attempt_finished", {
                             "result_status": "FAIL", "reason": "runner_exit_1",
                             "runner_returncode": 1, "timed_out": False,
                             "outcome": None, "watchdog_expirations": None,
                             "result_json_sha256": None, "elapsed_wall_s": 4.39,
                         })

    record = verify_supersedable_prelaunch_failure(launcher_log, root)
    assert record["failure_kind"] == "prelaunch_stamped_bridge_configuration_failure"
    assert record["classification"] == (
        "prelaunch_stamped_bridge_configuration_mismatch_no_sim_no_arm_no_motion"
    )
    assert record["bridge_config_source_sha256"] == hashlib.sha256(bridge.read_bytes()).hexdigest()
    assert record["source_identity_sha256"] == hashlib.sha256(
        (run_dir / "source_identity.json").read_bytes()
    ).hexdigest()

    (run_dir / "watchdog.jsonl").write_text("unexpected runtime evidence\n", encoding="utf-8")
    with pytest.raises(BenchmarkPlanError, match="unexpected runtime evidence"):
        verify_supersedable_prelaunch_failure(launcher_log, root)


def test_supersedable_worker_python_import_failure_requires_exact_no_motion_evidence(tmp_path: Path):
    from robot_aplus_rl.navigation_benchmark_ledger import append_attempt_event
    from robot_aplus_rl.navigation_benchmark_plan import digest

    root = tmp_path
    plan_dir = root / "ai/evidence/prior_worker_failure"
    plan_dir.mkdir(parents=True)
    launcher_dir = plan_dir / "launcher_logs"
    launcher_dir.mkdir()
    entry_id = "008-sac-indoor-held_out_test-00-02"
    run_dir = plan_dir / "attempts" / entry_id
    run_dir.mkdir(parents=True)
    entry = {
        "entry_id": entry_id,
        "scenario_id": "indoor-held_out_test-00-02",
        "method": "sac",
        "split": "held_out_test",
        "checkpoint_sha256": "a" * 64,
    }
    source_identity = {"capture_phase": "before_simulator_launch", "source_files": []}
    checkpoint_path = "/models/sac/final_model.zip"
    body = {
        "entries": [entry],
        "schedule_sha256": digest([entry]),
        "source_identity": source_identity,
        "checkpoints": {"sac": {"path": checkpoint_path, "sha256": "a" * 64}},
    }
    body["plan_sha256"] = digest(body)
    plan_path = plan_dir / "benchmark_plan.json"
    plan_path.write_text(json.dumps(body), encoding="utf-8")
    result = {
        "result": "FAIL",
        "scenario_id": entry["scenario_id"],
        "phase": "stage_c_validation_world_navigation_episode",
        "reason": "RuntimeError('policy worker exited during pre-load (1)')",
        "source_identity": {**source_identity, "captured_monotonic_ns": 22},
        "failure_event": {
            "reason": "RuntimeError('policy worker exited during pre-load (1)')",
            "supervisor_armed": False,
            "downstream_armed": False,
            "simulation_time_s": None,
            "readiness_evaluation": None,
            "policy_prearm_gate_checks": [],
        },
        "observer_counts": {
            "clock": 0, "scan": 0, "odom": 0, "tf": 0, "watchdog": 0,
            "ros_clock_publishers": 0,
        },
        "final_command_count": 0,
        "nonzero_final_command_count": 0,
        "nonzero_final_commands_after_stop": 0,
    }
    result_path = run_dir / "result.json"
    result_path.write_text(json.dumps(result), encoding="utf-8")
    (run_dir / "worker.jsonl").write_text("", encoding="utf-8")
    (run_dir / "final_commands.csv").write_text("wall_s,linear_x,angular_z\n", encoding="utf-8")
    (run_dir / "worker.log").write_text(
        "/home/researcher/robot_aplus_env/ai-venv/lib/python3.12/site-packages/torch/jit/_script.py\n"
        "ImportError: cannot import name 'Format' from 'typing_extensions' "
        "(/usr/lib/python3/dist-packages/typing_extensions.py)\n",
        encoding="utf-8",
    )
    launcher_log = launcher_dir / f"{entry_id}.log"
    launcher_log.write_text("policy worker exited during pre-load (1)\n", encoding="utf-8")
    command = [
        "/venv/bin/python", "verify_navigation_safety.py",
        "--benchmark-plan", str(plan_path.resolve()),
        "--benchmark-entry-id", entry_id,
        "--algorithm", "sac", "--checkpoint", checkpoint_path,
        "--expected-sha256", "a" * 64,
    ]
    ledger_path = plan_dir / "attempts.jsonl"
    append_attempt_event(ledger_path, body["plan_sha256"], entry_id,
                         "attempt_started", {"command": command})
    append_attempt_event(ledger_path, body["plan_sha256"], entry_id,
                         "attempt_finished", {
                             "result_status": "FAIL", "reason": "runner_exit_1",
                             "runner_returncode": 1, "timed_out": False,
                             "outcome": None, "watchdog_expirations": None,
                             "result_json_sha256": hashlib.sha256(result_path.read_bytes()).hexdigest(),
                             "launcher_log": str(launcher_log.resolve()),
                         })

    record = verify_supersedable_prelaunch_failure(result_path, root)
    assert record["classification"] == (
        "prelaunch_policy_worker_python_environment_failure_no_sim_no_arm_no_motion"
    )
    assert record["method"] == "sac"
    assert record["result_sha256"] == hashlib.sha256(result_path.read_bytes()).hexdigest()

    (run_dir / "watchdog.jsonl").write_text("", encoding="utf-8")
    with pytest.raises(BenchmarkPlanError, match="simulator or armed-runtime evidence"):
        verify_supersedable_prelaunch_failure(result_path, root)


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
    current={**prior,"tracked_patch_sha256":"changed-tracked-patch","source_files":[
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


def test_same_source_adoption_ignores_only_capture_time():
    previous = {
        "git_head": "head",
        "boot_id": "boot",
        "source_status_sha256": "status",
        "tracked_patch_sha256": "patch",
        "source_files": [{"path": "runtime.py", "sha256": "a" * 64}],
        "captured_monotonic_ns": 100,
    }
    current = {**previous, "captured_monotonic_ns": 200}
    assert _source_file_changes(previous, current) == []

    current["tracked_patch_sha256"] = "different"
    with pytest.raises(BenchmarkPlanError, match="different source identities"):
        _source_file_changes(previous, current)


def test_prearm_trace_barrier_adoption_requires_exact_source_hashes():
    prior_rows = [
        ("ai/scripts/verify_navigation_safety.py", "4ae988e16230d6836484683bc478d64dee87747eeaaea223945dd710558cd9fc", "6cf3fb6d38b23cc4fe87303772b4a11fe66d25ad67b88c5b1547f5583dc33e56"),
        ("ai/src/robot_aplus_rl/command_trace.py", "c2edd45b5544f4c2b704eaf3dab4977c836211ab6bff7861eed1dad1e8338cd4", "beab3ba1a0612765a33746822e03578f1b9e2ac9de5197c14b2794288fef93ee"),
        ("ai/src/robot_aplus_rl/policy_trace.py", "492e6e8aef1ed72b85ef707a21585fbb497e7343ed453b4633dbfefa12a6b1cc", "15b8bde97d353a8e4513b46888bdbaa32ff4e6e787cc6376d77caa9f61b6c2b4"),
        ("ai/src/robot_aplus_rl/ros_policy_worker.py", "a334b42ddc2d8cf8e6a370bb2e1edc0c4f4d6cd02b01d4ac014642314d79e79d", "2ae72ef25ee58ac7c6b67ecd38e72ddc89d9f35a7c7a16cc00cc90424b74c4ea"),
    ]
    prior = {"git_head": "head", "boot_id": "boot", "source_status_sha256": "status",
             "source_files": [{"path": path, "sha256": old} for path, old, _ in prior_rows]}
    current = {**prior, "source_files": [
        {"path": path, "sha256": new} for path, _, new in prior_rows
    ]}

    changed = _source_file_changes(prior, current)
    assert {row["path"] for row in changed} == {row[0] for row in prior_rows}

    current["source_files"][0]["sha256"] = "f" * 64
    with pytest.raises(BenchmarkPlanError, match="compatibility allowlist"):
        _source_file_changes(prior, current)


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
    monkeypatch.setattr(plan_module, "_verify_config", lambda *_, **__: checked)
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
    localization = tmp_path / "localization.yaml"
    localization.write_text("amcl: {}\n", encoding="utf-8")
    localization_source = tmp_path / "source_nav2.yaml"
    localization_source.write_text("amcl: {}\n", encoding="utf-8")
    lifecycle = tmp_path / plan_module.LIFECYCLE_REQUIREMENTS
    lifecycle.parent.mkdir(parents=True)
    lifecycle.write_text("lifecycle: pinned\n", encoding="utf-8")
    roster_hash = plan_module.digest(scenarios)
    protocol.write_text(json.dumps({"benchmark": {
        "methods": ["PPO", "SAC"],
        "policy_runtime_profile": plan_module.QUALIFIED_C2_POLICY_RUNTIME_PROFILE,
        "localization_params": "localization.yaml",
        "localization_params_sha256": plan_module.sha256_file(localization),
        "localization_profile_provenance": {
            "source_config": "source_nav2.yaml",
            "source_config_sha256": plan_module.sha256_file(localization_source),
            "projected_sections": ["amcl"],
        },
        "scenario_manifest_sha256": plan_module.sha256_file(manifest),
        "held_out_test_scenario_list_sha256": roster_hash,
        "held_out_test": {"total_scenarios": 3, "categories": {"open": 1, "indoor": 1, "narrow": 1}},
    }}))
    checkpoints = {method: {"sha256": char * 64} for method, char in (("ppo", "1"), ("sac", "2"))}
    source = {key: "e" * 64 for key in ("git_head", "working_tree_source_sha256", "dirty_patch_sha256",
                                       "source_status_sha256", "tracked_patch_sha256")}
    hashes = {
        "scenario_manifest": plan_module.sha256_file(manifest),
        "protocol": plan_module.sha256_file(protocol),
        "localization_params": plan_module.sha256_file(localization),
        "localization_source_params": plan_module.sha256_file(localization_source),
        "lifecycle_requirements": plan_module.sha256_file(lifecycle),
    }
    namespace = plan_module._entry_namespace(hashes, source, checkpoints)
    entries = plan_module.build_schedule_entries(
        scenarios, checkpoints, None,
        {row["layout_id"]: row["map_image_sha256"] for row in layouts},
        entry_identity_sha256=namespace, methods=plan_module.POLICY_METHODS,
    )
    plan = {
        "workspace_root": str(tmp_path), "methods": ["ppo", "sac"],
        "policy_runtime_profile": plan_module.QUALIFIED_C2_POLICY_RUNTIME_PROFILE,
        "config_paths": {
            "scenario_manifest": str(manifest), "protocol": str(protocol),
            "localization_params": str(localization),
            "localization_source_params": str(localization_source),
            "lifecycle_requirements": str(lifecycle),
        },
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
