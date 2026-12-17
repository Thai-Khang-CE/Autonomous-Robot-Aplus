from __future__ import annotations

import fcntl
import json
import subprocess
import sys
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import run_navigation_benchmark as runner


def _fake_plan(tmp_path: Path) -> tuple[Path, dict]:
    (tmp_path / "ai/evidence").mkdir(parents=True)
    plan_path = tmp_path / "benchmark_plan.json"
    entry = {
        "entry_id": "001-nav2-open-00",
        "scenario_id": "open-00",
        "method": "nav2",
        "split": "held_out_test",
    }
    authorization = {"granted_by_user": True, "physical_hardware": False}
    protocol = tmp_path / "protocol.yaml"
    protocol.write_text(json.dumps({
        "protocol_status": "user_authorized_working_protocol",
        "motion_authorization": authorization,
    }))
    plan = {
        "workspace_root": str(tmp_path),
        "motion_authorization": authorization,
        "config_sha256": {"protocol": runner.sha256_file(protocol)},
        "protocol_status": "user_authorized_working_protocol",
        "plan_sha256": "a" * 64,
        "config_paths": {
            "scenario_manifest": str(tmp_path / "manifest.yaml"),
            "nav2_params": str(tmp_path / "nav2.yaml"),
            "localization_params": str(tmp_path / "amcl.yaml"),
            "policy_manifest": str(tmp_path / "policies.yaml"),
            "protocol": str(tmp_path / "protocol.yaml"),
            "runtime_contract": str(tmp_path / "runtime.yaml"),
        },
        "acceptance_limits": {
            "watchdog_timeout_s": 0.3,
            "emergency_stop_wall_s": 0.85,
        },
        "entries": [entry],
    }
    plan_path.write_text(json.dumps(plan), encoding="utf-8")
    return plan_path, plan


def test_dry_run_previews_without_claiming_runs_or_creating_ledger(tmp_path: Path, monkeypatch):
    plan_path, plan = _fake_plan(tmp_path)
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    monkeypatch.setattr(runner, "load_benchmark_plan", lambda path: plan)
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)
    result = runner.execute_plan(
        plan_path,
        workspace_root=tmp_path,
        max_episodes=1,
        external_timeout_s=600.0,
        dry_run=True,
        confirm_motion=False,
    )
    assert result["result"] == "DRY_RUN"
    assert result["new_entries_run"] == 0
    assert result["entries_previewed"] == 1
    assert result["finished_entries"] == 0
    assert result["remaining_entries"] == 1
    assert not (tmp_path / "attempts.jsonl").exists()
    assert not (tmp_path / "attempts").exists()
    assert not (tmp_path / "launcher_logs").exists()


@pytest.mark.parametrize(
    ("runner_status", "outcome", "expiration_count", "expected"),
    [
        ("PASS", "success", 0, ("PASS", None, False)),
        ("PASS", "collision", 0, ("PASS", None, False)),
        ("PASS", "timeout", 0, ("PASS", None, False)),
        ("PASS", "safety_abort", 0, ("PASS", None, False)),
        ("PASS", "success", 1, ("FAIL", "watchdog_expiration_requires_review", True)),
        ("PASS", "safety_abort", 1, ("FAIL", "watchdog_expiration_requires_review", True)),
        ("FAIL", "safety_abort", 0, ("FAIL", "runner_result_not_PASS", True)),
        ("FAIL", None, 0, ("FAIL", "runner_result_not_PASS", True)),
        ("PASS", "timeout", None, ("FAIL", "missing_or_invalid_watchdog_trace", True)),
        ("PASS", None, 0, ("FAIL", "missing_or_invalid_navigation_outcome", True)),
    ],
)
def test_protocol_episode_outcomes_are_distinct_from_watchdog_failure(
    runner_status, outcome, expiration_count, expected
):
    assert runner._classify_attempt(runner_status, outcome, expiration_count) == expected


@pytest.mark.parametrize(
    ("status", "reason", "runner_status", "outcome", "expirations", "expected"),
    [
        ("FAIL", "runner_result_not_PASS", "FAIL", None, 0,
         ("FAIL", "runner_result_not_PASS", True)),
        ("PASS", None, "PASS", "timeout", 0, ("PASS", None, False)),
        ("PASS", None, "PASS", "safety_abort", 0, ("PASS", None, False)),
        ("FAIL", "external_wall_timeout", "PASS", "timeout", 0,
         ("FAIL", "external_wall_timeout", True)),
    ],
)
def test_finished_attempt_review_policy_distinguishes_runtime_failure_from_navigation_timeout(
    status, reason, runner_status, outcome, expirations, expected
):
    assert runner._finalize_attempt_classification(
        status, reason, runner_status, outcome, expirations
    ) == expected


def test_executor_records_runtime_failure_without_navigation_outcome_for_review(tmp_path, monkeypatch):
    from robot_aplus_rl import nav2_runtime_dependencies

    plan_path, plan = _fake_plan(tmp_path)
    monkeypatch.setattr(runner, "validate_plan_current", lambda *_: None)
    monkeypatch.setattr(runner, "frozen_lifecycle_requirements", lambda *_: {})
    monkeypatch.setattr(
        nav2_runtime_dependencies, "verify_navigation_runtime_dependencies", lambda *_: {}
    )

    class FailedVerifier:
        def __init__(self, command, **kwargs):
            run_dir = Path(command[command.index("--output") + 1])
            run_dir.mkdir(parents=True)
            (run_dir / "result.json").write_text(json.dumps({
                "result": "FAIL", "scenario_id": "open-00",
                "navigation_method": "nav2", "episode": {},
            }))
            (run_dir / "watchdog.jsonl").write_text('{"event":"watchdog_started"}\n')

        def wait(self, timeout=None):
            return 1

    monkeypatch.setattr(runner.subprocess, "Popen", FailedVerifier)

    with pytest.raises(runner.LedgerError, match="stopping after first failed"):
        runner._execute_entries(
            plan_path, plan, tmp_path, max_episodes=1,
            external_timeout_s=60.0, dry_run=False,
        )

    state = runner.read_attempt_ledger(
        tmp_path / "attempts.jsonl", plan["plan_sha256"]
    )["states"][plan["entries"][0]["entry_id"]]
    finish = state["finish"]["payload"]
    assert finish["result_status"] == "FAIL"
    assert finish["reason"] == "runner_exit_1"
    assert finish["outcome"] is None
    assert finish["watchdog_expirations"] == 0
    assert finish["requires_review"] is True


def test_exact_c1_profile_passes_runner_gate_without_launching_during_test(tmp_path, monkeypatch):
    from robot_aplus_rl.navigation_benchmark_plan import QUALIFIED_C2_POLICY_RUNTIME_PROFILE

    plan_path, plan = _fake_plan(tmp_path)
    plan["methods"] = ["ppo", "sac"]
    plan["entries"][0]["method"] = "ppo"
    plan["policy_runtime_profile"] = QUALIFIED_C2_POLICY_RUNTIME_PROFILE
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    monkeypatch.setenv("ROBOT_APLUS_SOURCE_DEADLINE_NS", "140000000")
    monkeypatch.setattr(runner, "load_benchmark_plan", lambda _: plan)
    monkeypatch.setattr(runner, "validate_plan_current", lambda *_: None)
    monkeypatch.setattr(runner, "_execute_entries", lambda *args, **kwargs: {"result": "EXECUTION_READY"})

    result = runner.execute_plan(
        plan_path, workspace_root=tmp_path, max_episodes=1,
        external_timeout_s=600.0, dry_run=False, confirm_motion=True,
    )
    assert result == {"result": "EXECUTION_READY"}


@pytest.mark.parametrize("method", ["nav2", "ppo", "sac"])
def test_benchmark_command_uses_episode_owned_abort_monitor(method, tmp_path: Path):
    _, plan = _fake_plan(tmp_path)
    entry = dict(plan["entries"][0], method=method)
    if method in {"ppo", "sac"}:
        from robot_aplus_rl.navigation_benchmark_plan import QUALIFIED_C2_POLICY_RUNTIME_PROFILE
        plan["policy_runtime_profile"] = QUALIFIED_C2_POLICY_RUNTIME_PROFILE
        import hashlib
        checkpoint = tmp_path / f"{method}.zip"
        checkpoint.write_bytes(b"frozen")
        plan["checkpoints"] = {method: {
            "path": str(checkpoint),
            "sha256": hashlib.sha256(checkpoint.read_bytes()).hexdigest(),
        }}
    command = runner._command({**plan, "_plan_path": str(tmp_path / "plan.json")},
                              entry, tmp_path / "run")
    assert "--navigation-episode" in command
    assert command[command.index("--episode-timeout-sim-s") + 1] == "120"
    assert "--episode-timeout-s" not in command
    assert "--exercise-external-abort-guard" not in command
    if method in {"ppo", "sac"}:
        assert "--localization-params" in command
        assert "--nav2-params" not in command
        assert command[command.index("--localization-params") + 1] == plan["config_paths"]["localization_params"]
        assert "--nav2-composed" in command
        assert command[command.index("--software-render-threads") + 1] == "2"
        assert command[command.index("--policy-goal-approach-tolerance-m") + 1] == "0.15"
    else:
        assert "--nav2-params" in command
    assert command[command.index("--policy-max-linear-mps") + 1] == "0.07"
    assert command[command.index("--policy-max-angular-radps") + 1] == "0.15"


def test_unqualified_nav2_dependency_stops_before_ledger_or_launch(tmp_path, monkeypatch):
    from robot_aplus_rl import nav2_runtime_dependencies as dependencies
    plan_path, plan = _fake_plan(tmp_path)
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    monkeypatch.setattr(runner, "load_benchmark_plan", lambda path: plan)
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)
    def reject(_path):
        raise dependencies.Nav2RuntimeError("unqualified lifecycle library")
    monkeypatch.setattr(dependencies, "verify_stage_c_nav2_runtime", reject)
    def forbidden(*args, **kwargs):
        pytest.fail("must not create simulator/worker process after dependency failure")
    monkeypatch.setattr(runner.subprocess, "Popen", forbidden)
    with pytest.raises(dependencies.Nav2RuntimeError, match="unqualified"):
        runner.execute_plan(plan_path, workspace_root=tmp_path, max_episodes=1,
                            external_timeout_s=600., dry_run=False, confirm_motion=True)
    assert not (tmp_path / "attempts.jsonl").exists()
    assert not (tmp_path / "attempts").exists()



def test_workspace_lock_blocks_a_second_plan_but_allows_dry_run(tmp_path, monkeypatch):
    first_path, plan = _fake_plan(tmp_path)
    second_path = tmp_path / "other-plan.json"
    second_path.write_text(first_path.read_text())
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    monkeypatch.setattr(runner, "load_benchmark_plan", lambda path: plan)
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)
    options = dict(workspace_root=tmp_path, max_episodes=1, external_timeout_s=60.0)
    lock = tmp_path / "ai/evidence/.navigation-benchmark-runtime.lock"
    with lock.open("a") as owner:
        fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(runner.LedgerError, match="owns this workspace runtime"):
            runner.execute_plan(second_path, dry_run=False, confirm_motion=True, **options)
        assert runner.execute_plan(second_path, dry_run=True, confirm_motion=False,
                                   **options)["entries_previewed"] == 1
    assert not (tmp_path / "attempts").exists()
    assert not (tmp_path / "attempts.jsonl").exists()


def test_executor_releases_workspace_lock_after_failure(tmp_path, monkeypatch):
    plan_path, plan = _fake_plan(tmp_path)
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    monkeypatch.setattr(runner, "load_benchmark_plan", lambda path: plan)
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)

    child = None
    lock = tmp_path / "ai/evidence/.navigation-benchmark-runtime.lock"

    def failing_execution(*args, lock_fd, **kwargs):
        nonlocal child
        child = subprocess.Popen(
            [sys.executable, "-c", "import sys; sys.stdin.read()"],
            stdin=subprocess.PIPE, pass_fds=(lock_fd,),
        )
        raise runner.LedgerError("fixture failure")

    monkeypatch.setattr(runner, "_execute_entries", failing_execution)
    try:
        with pytest.raises(runner.LedgerError, match="fixture failure"):
            runner.execute_plan(plan_path, workspace_root=tmp_path, max_episodes=1,
                                external_timeout_s=60.0, dry_run=False, confirm_motion=True)
        assert child is not None and child.poll() is None
        with lock.open("a") as contender:
            with pytest.raises(BlockingIOError):
                fcntl.flock(contender, fcntl.LOCK_EX | fcntl.LOCK_NB)
    finally:
        if child is not None:
            child.communicate(timeout=5)
    with lock.open("a") as contender:
        fcntl.flock(contender, fcntl.LOCK_EX | fcntl.LOCK_NB)


def test_resume_rejects_changed_prior_result_before_any_spawn(tmp_path, monkeypatch):
    plan_path, plan = _fake_plan(tmp_path)
    prior, = plan["entries"]
    plan["entries"].append(dict(prior, entry_id="002-nav2-open-01", scenario_id="open-01"))
    run_dir = tmp_path / "attempts" / prior["entry_id"]
    run_dir.mkdir(parents=True)
    result_path = run_dir / "result.json"
    result_path.write_text('{"result":"PASS"}')
    ledger_path = tmp_path / "attempts.jsonl"
    runner.append_attempt_event(ledger_path, plan["plan_sha256"], prior["entry_id"], "attempt_started")
    runner.append_attempt_event(
        ledger_path, plan["plan_sha256"], prior["entry_id"], "attempt_finished",
        {"result_status": "PASS", "run_directory": str(run_dir),
         "result_json_sha256": runner.sha256_file(result_path)},
    )
    ledger_before = ledger_path.read_bytes()
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)

    preview = runner._execute_entries(plan_path, plan, tmp_path, None, 600.0, True)
    assert preview["entries_previewed"] == preview["finished_entries"] == 1
    result_path.write_text('{"result":"CHANGED"}')
    monkeypatch.setattr(
        runner.subprocess, "Popen",
        lambda *args, **kwargs: pytest.fail("must not spawn after prior evidence changes"),
    )

    with pytest.raises(runner.LedgerError, match="prior PASS result is absent or changed"):
        runner._execute_entries(plan_path, plan, tmp_path, None, 600.0, False)

    assert ledger_path.read_bytes() == ledger_before
    assert not (tmp_path / "launcher_logs").exists()


@pytest.mark.parametrize("orphan_kind", ["attempt_directory", "dangling_launcher_log"])
def test_resume_rejects_later_untracked_output_before_limited_batch(
    tmp_path, monkeypatch, orphan_kind,
):
    from robot_aplus_rl import nav2_runtime_dependencies

    plan_path, plan = _fake_plan(tmp_path)
    first, = plan["entries"]
    later_id = "002-nav2-open-01"
    plan["entries"].append(dict(first, entry_id=later_id, scenario_id="open-01"))
    if orphan_kind == "attempt_directory":
        orphan = tmp_path / "attempts" / later_id
        orphan.mkdir(parents=True)
        evidence = orphan / "result.json"
        evidence.write_text("preserved")
    else:
        orphan = tmp_path / "launcher_logs" / (later_id + ".log")
        orphan.parent.mkdir()
        orphan.symlink_to(tmp_path / "missing-launcher-log")

    def forbidden(*args, **kwargs):
        pytest.fail("untracked evidence must block runtime setup and execution")

    monkeypatch.setattr(nav2_runtime_dependencies, "verify_navigation_runtime_dependencies",
                        forbidden)
    monkeypatch.setattr(runner.subprocess, "Popen", forbidden)
    with pytest.raises(runner.LedgerError, match=f"output already exists.*{later_id}"):
        runner._execute_entries(plan_path, plan, tmp_path, 1, 600.0, False)

    assert not (tmp_path / "attempts.jsonl").exists()
    if orphan_kind == "attempt_directory":
        assert evidence.read_text() == "preserved"
    else:
        assert orphan.readlink() == tmp_path / "missing-launcher-log"


def test_spawn_error_records_terminal_failure_and_blocks_resume(tmp_path, monkeypatch):
    import errno

    from robot_aplus_rl import nav2_runtime_dependencies

    plan_path, plan = _fake_plan(tmp_path)
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)
    monkeypatch.setattr(nav2_runtime_dependencies, "verify_navigation_runtime_dependencies",
                        lambda path: {})
    launches = []

    def fail_to_spawn(command, **kwargs):
        launches.append(command)
        raise FileNotFoundError(errno.ENOENT, "injected missing verifier")

    monkeypatch.setattr(runner.subprocess, "Popen", fail_to_spawn)
    with pytest.raises(runner.LedgerError, match="verifier_launch_failed"):
        runner._execute_entries(plan_path, plan, tmp_path, None, 600.0, False, lock_fd=9)

    ledger = runner.read_attempt_ledger(tmp_path / "attempts.jsonl", plan["plan_sha256"])
    start, finish = ledger["events"]
    assert start["event"] == "attempt_started" and finish["event"] == "attempt_finished"
    payload = finish["payload"]
    assert payload["result_status"] == "FAIL" and payload["runner_returncode"] is None
    assert payload["outcome"] is None and payload["result_json_sha256"] is None
    assert payload["launch_error"] == {"type": "FileNotFoundError", "errno": errno.ENOENT}
    assert runner.sha256_file(Path(payload["launcher_log"])) == payload["launcher_log_sha256"]

    with pytest.raises(runner.LedgerError, match="prior attempt failed"):
        runner._execute_entries(plan_path, plan, tmp_path, None, 600.0, False, lock_fd=9)
    assert len(launches) == 1



def test_operator_interrupt_stops_child_and_records_nonresumable_failure(tmp_path, monkeypatch):
    from robot_aplus_rl import nav2_runtime_dependencies

    plan_path, plan = _fake_plan(tmp_path)
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)
    monkeypatch.setattr(nav2_runtime_dependencies, "verify_navigation_runtime_dependencies",
                        lambda path: {})
    stopped = []

    class InterruptedChild:
        def wait(self, *, timeout):
            raise KeyboardInterrupt

    child = InterruptedChild()
    monkeypatch.setattr(runner.subprocess, "Popen", lambda *args, **kwargs: child)

    def stop(process, grace):
        stopped.append((process, grace))
        return -2

    monkeypatch.setattr(runner, "_terminate_runner", stop)
    with pytest.raises(KeyboardInterrupt):
        runner._execute_entries(plan_path, plan, tmp_path, None, 600.0, False, lock_fd=9)

    assert stopped == [(child, 30)]
    ledger_path = tmp_path / "attempts.jsonl"
    ledger = runner.read_attempt_ledger(ledger_path, plan["plan_sha256"])
    payload = ledger["events"][-1]["payload"]
    assert payload["result_status"] == "FAIL"
    assert payload["reason"] == "operator_interrupt"
    assert payload["requires_review"] is True
    with pytest.raises(runner.LedgerError, match="prior attempt failed"):
        runner._execute_entries(plan_path, plan, tmp_path, None, 600.0, True)


@pytest.mark.parametrize(("result_bytes", "trace_bytes", "expected_reason", "review"), [
    (None, None, "missing_or_invalid_watchdog_trace", True),
    (None, b"", "missing_or_invalid_watchdog_trace", True),
    (None, b"[]\n", "missing_or_invalid_watchdog_trace", True),
    (None, b"\xff", "missing_or_invalid_watchdog_trace", True),
    (b"\xff", b'{"event":"watchdog_expired"}\n', "missing_or_invalid_result_json", True),
])
def test_runner_records_failure_and_stops_on_corrupt_evidence(
    tmp_path, monkeypatch, result_bytes, trace_bytes, expected_reason, review,
):
    from robot_aplus_rl import benchmark_result_ingestion, nav2_runtime_dependencies

    plan_path, plan = _fake_plan(tmp_path)
    first, = plan["entries"]
    plan["entries"].append(dict(first, entry_id="002-nav2-open-01", scenario_id="open-01"))
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)
    monkeypatch.setattr(nav2_runtime_dependencies, "verify_navigation_runtime_dependencies",
                        lambda path: {})
    monkeypatch.setattr(benchmark_result_ingestion, "ingest_navigation_runs",
                        lambda *args, **kwargs: pytest.fail("invalid evidence reached ingestion"))
    run_dir = tmp_path / "attempts" / first["entry_id"]

    class FinishedVerifier:
        def wait(self, *, timeout):
            return 0

    def spawn(*args, **kwargs):
        run_dir.mkdir()
        result = {"result": "PASS", "scenario_id": first["scenario_id"],
                  "navigation_method": "nav2", "episode": {"outcome": "timeout"}}
        (run_dir / "result.json").write_bytes(
            json.dumps(result).encode("utf-8") if result_bytes is None else result_bytes)
        if trace_bytes is not None:
            (run_dir / "watchdog.jsonl").write_bytes(trace_bytes)
        return FinishedVerifier()

    monkeypatch.setattr(runner.subprocess, "Popen", spawn)
    with pytest.raises(runner.LedgerError, match=expected_reason):
        runner._execute_entries(plan_path, plan, tmp_path, None, 600.0, False, lock_fd=9)
    ledger = runner.read_attempt_ledger(tmp_path / "attempts.jsonl", plan["plan_sha256"])
    assert list(ledger["states"]) == [first["entry_id"]]
    finish = ledger["states"][first["entry_id"]]["finish"]["payload"]
    assert (finish["result_status"], finish["reason"], finish["requires_review"]) == (
        "FAIL", expected_reason, review)
    assert finish["result_json_sha256"] == runner.sha256_file(run_dir / "result.json")
    trace_path = run_dir / "watchdog.jsonl"
    assert finish["watchdog_jsonl_sha256"] == (
        runner.sha256_file(trace_path) if trace_bytes is not None else None)


@pytest.mark.parametrize("changed_artifact", ["result.json", "watchdog.jsonl"])
def test_runner_refuses_bytes_changed_before_ingestion(tmp_path, monkeypatch, changed_artifact):
    from robot_aplus_rl import benchmark_result_ingestion, nav2_runtime_dependencies

    plan_path, plan = _fake_plan(tmp_path)
    entry, = plan["entries"]
    monkeypatch.setattr(runner, "validate_plan_current", lambda *args: None)
    monkeypatch.setattr(nav2_runtime_dependencies, "verify_navigation_runtime_dependencies",
                        lambda path: {})
    run_dir = tmp_path / "attempts" / entry["entry_id"]
    run_dir.mkdir(parents=True)
    result_path = run_dir / "result.json"
    result_path.write_text(json.dumps({
        "result": "PASS", "scenario_id": entry["scenario_id"],
        "navigation_method": "nav2", "episode": {"outcome": "timeout"},
    }), encoding="utf-8")
    trace_path = run_dir / "watchdog.jsonl"
    trace_path.write_text('{"event":"episode_timeout"}\n', encoding="utf-8")
    original = {path.name: runner.sha256_file(path) for path in (result_path, trace_path)}
    pending = run_dir.with_name("staged")
    run_dir.rename(pending)

    class FinishedVerifier:
        def wait(self, *, timeout):
            pending.rename(run_dir)
            return 0

    def ingest(*args, **kwargs):
        with (run_dir / changed_artifact).open("a", encoding="utf-8") as stream:
            stream.write("\n")
        return {"receipts": [{"evidence_sha256": {
            path.name: runner.sha256_file(path) for path in (result_path, trace_path)
        }}]}

    monkeypatch.setattr(runner.subprocess, "Popen", lambda *args, **kwargs: FinishedVerifier())
    monkeypatch.setattr(benchmark_result_ingestion, "ingest_navigation_runs", ingest)
    with pytest.raises(runner.LedgerError, match="episode evidence changed during validation"):
        runner._execute_entries(plan_path, plan, tmp_path, None, 600.0, False, lock_fd=9)
    ledger = runner.read_attempt_ledger(tmp_path / "attempts.jsonl", plan["plan_sha256"])
    finish = ledger["states"][entry["entry_id"]]["finish"]["payload"]
    assert finish["result_status"] == "FAIL"
    assert finish["result_json_sha256"] == original["result.json"]
    assert finish["watchdog_jsonl_sha256"] == original["watchdog.jsonl"]


@pytest.mark.parametrize("changed_artifact", ["trace", "launcher_log", "removed_launcher_log"])
def test_resume_rejects_changed_evidence_even_when_result_is_unchanged(
    tmp_path, monkeypatch, changed_artifact,
):
    from robot_aplus_rl import benchmark_result_ingestion, nav2_runtime_dependencies

    plan_path, plan = _fake_plan(tmp_path)
    first, = plan["entries"]
    plan["entries"].append(dict(first, entry_id="002-nav2-open-01", scenario_id="open-01"))
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)
    monkeypatch.setattr(nav2_runtime_dependencies, "verify_navigation_runtime_dependencies",
                        lambda path: {})

    run_dir = tmp_path / "attempts" / first["entry_id"]
    result_path = run_dir / "result.json"
    trace_path = run_dir / "watchdog.jsonl"
    launched = []

    class FinishedVerifier:
        def wait(self, *, timeout):
            return 0

    def spawn(*args, **kwargs):
        assert not launched
        launched.append(True)
        run_dir.mkdir()
        result_path.write_text(json.dumps({
            "result": "PASS", "scenario_id": first["scenario_id"],
            "navigation_method": "nav2", "episode": {"outcome": "success"},
        }), encoding="utf-8")
        trace_path.write_text('{"event":"command_receive"}\n', encoding="utf-8")
        return FinishedVerifier()

    monkeypatch.setattr(runner.subprocess, "Popen", spawn)
    monkeypatch.setattr(benchmark_result_ingestion, "ingest_navigation_runs",
                        lambda paths, **kwargs: {"receipts": [{"evidence_sha256": {
                            path.name: runner.sha256_file(path) for path in (result_path, trace_path)
                        }}]})
    assert runner._execute_entries(plan_path, plan, tmp_path, 1, 600.0, False,
                                   lock_fd=9)["finished_entries"] == 1
    ledger = runner.read_attempt_ledger(tmp_path / "attempts.jsonl", plan["plan_sha256"])
    finish = ledger["events"][-1]["payload"]
    assert finish["evidence_sha256"]["watchdog.jsonl"] == runner.sha256_file(trace_path)
    assert runner._execute_entries(plan_path, plan, tmp_path, 1, 600.0, True)["entries_previewed"] == 1

    log_path = tmp_path / "launcher_logs" / (first["entry_id"] + ".log")
    assert finish["launcher_log_sha256"] == runner.sha256_file(log_path)
    if changed_artifact == "trace":
        trace_path.write_text('{"event":"watchdog_expired"}\n', encoding="utf-8")
        expected_error = "prior PASS episode evidence is absent or changed"
    else:
        if changed_artifact == "launcher_log":
            log_path.write_text("changed launcher output", encoding="utf-8")
        else:
            log_path.unlink()
        expected_error = "prior PASS launcher log is absent or changed"
    assert runner.sha256_file(result_path) == finish["result_json_sha256"]
    with pytest.raises(runner.LedgerError, match=expected_error):
        runner._execute_entries(plan_path, plan, tmp_path, None, 600.0, False, lock_fd=9)
    assert len(launched) == 1


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ("review_protocol", "does not record Gazebo-only user authorization"),
        ("physical_hardware", "does not record Gazebo-only user authorization"),
        ("plan_mismatch", "plan motion authorization differs"),
        ("changed_bytes", "frozen config changed: protocol"),
    ],
)
def test_motion_authorization_is_checked_before_opening_a_run(tmp_path, monkeypatch, change, reason):
    plan_path, plan = _fake_plan(tmp_path)
    protocol_path = Path(plan["config_paths"]["protocol"])
    protocol = json.loads(protocol_path.read_text())
    if change == "review_protocol":
        protocol["protocol_status"] = "review_only_pending_freeze"
    elif change == "physical_hardware":
        protocol["motion_authorization"]["physical_hardware"] = True
    elif change == "plan_mismatch":
        plan["motion_authorization"] = {"granted_by_user": True, "physical_hardware": False,
                                        "scope": "different from the protocol"}
    if change != "plan_mismatch":
        protocol_path.write_text(json.dumps(protocol) + "\n")
        if change != "changed_bytes":
            plan["config_sha256"]["protocol"] = runner.sha256_file(protocol_path)

    monkeypatch.setattr(runner, "load_benchmark_plan", lambda _: plan)
    monkeypatch.setattr(runner, "validate_plan_current", lambda *_: None)

    def must_not_execute(*args, **kwargs):
        pytest.fail("execution must stop at the authorization boundary")

    monkeypatch.setattr(runner, "_execute_entries", must_not_execute)
    with pytest.raises(runner.BenchmarkPlanError, match=reason):
        runner.execute_plan(
            plan_path, workspace_root=tmp_path, max_episodes=1,
            external_timeout_s=60.0, dry_run=False, confirm_motion=True,
        )
    assert not (tmp_path / "attempts.jsonl").exists()
    assert not (tmp_path / "ai/evidence/.navigation-benchmark-runtime.lock").exists()


def test_evidence_storage_preflight_rejects_low_backing_volume(tmp_path, monkeypatch):
    from types import SimpleNamespace

    plan_path, plan = _fake_plan(tmp_path)
    backing = tmp_path / "backing"
    backing.mkdir()
    monkeypatch.setattr(Path, "is_mount", lambda self: self == backing)
    monkeypatch.setattr(runner.shutil, "disk_usage",
                        lambda path: SimpleNamespace(free=49 if path == backing else 100))
    with pytest.raises(runner.LedgerError, match="49 available bytes, 50 required"):
        runner._execute_entries(plan_path, plan, tmp_path, None, 60, True,
                                min_evidence_free_bytes=50, evidence_backing_volume=backing)
    assert not (tmp_path / "attempts.jsonl").exists()
    assert not (tmp_path / "attempts").exists()


def test_evidence_storage_rechecks_before_start(tmp_path, monkeypatch):
    from types import SimpleNamespace

    from robot_aplus_rl import nav2_runtime_dependencies

    plan_path, plan = _fake_plan(tmp_path)
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)
    monkeypatch.setattr(nav2_runtime_dependencies, "verify_navigation_runtime_dependencies",
                        lambda path: {})
    free = iter((100, 49))
    monkeypatch.setattr(runner.shutil, "disk_usage", lambda path: SimpleNamespace(free=next(free)))

    def forbidden(*args, **kwargs):
        pytest.fail("low storage must stop before process creation")

    monkeypatch.setattr(runner.subprocess, "Popen", forbidden)
    with pytest.raises(runner.LedgerError, match="49 available bytes, 50 required"):
        runner._execute_entries(plan_path, plan, tmp_path, None, 60, False,
                                min_evidence_free_bytes=50)
    assert not (tmp_path / "attempts.jsonl").exists()
    assert not list((tmp_path / "launcher_logs").iterdir())


def test_evidence_storage_receipt_is_recorded_in_start_event(tmp_path, monkeypatch):
    from types import SimpleNamespace

    from robot_aplus_rl import nav2_runtime_dependencies

    plan_path, plan = _fake_plan(tmp_path)
    monkeypatch.setattr(runner, "validate_plan_current", lambda plan, root: None)
    monkeypatch.setattr(nav2_runtime_dependencies, "verify_navigation_runtime_dependencies",
                        lambda path: {})
    monkeypatch.setattr(runner.shutil, "disk_usage", lambda path: SimpleNamespace(free=200))

    def fail_to_spawn(*args, **kwargs):
        raise FileNotFoundError("injected missing verifier")

    monkeypatch.setattr(runner.subprocess, "Popen", fail_to_spawn)
    with pytest.raises(runner.LedgerError, match="verifier_launch_failed"):
        runner._execute_entries(plan_path, plan, tmp_path, None, 60, False,
                                min_evidence_free_bytes=50)
    ledger = runner.read_attempt_ledger(tmp_path / "attempts.jsonl", plan["plan_sha256"])
    assert ledger["events"][0]["payload"]["evidence_storage"] == {
        "minimum_free_bytes": 50,
        "observed_free_bytes": {
            str(tmp_path): 200, str(tmp_path / "attempts"): 200,
            str(tmp_path / "launcher_logs"): 200,
        },
    }


@pytest.mark.parametrize(("deadline_ns", "runtime_deadline", "reason"), [
    (None, "140000000", "differs from the frozen plan"),
    (140_000_000, None, "differs from the frozen plan"),
    (140_000_000, "150000000", "differs from the frozen plan"),
    (140_000_000, "140000000", "exact C1-qualified PPO/SAC profile"),
])
def test_unqualified_source_deadline_does_not_consume_held_out_attempt(
    tmp_path, monkeypatch, deadline_ns, runtime_deadline, reason,
):
    plan_path, plan = _fake_plan(tmp_path)
    if deadline_ns is not None:
        plan["policy_runtime_profile"] = {"command_source_deadline_ns": deadline_ns}
    if runtime_deadline is None:
        monkeypatch.delenv("ROBOT_APLUS_SOURCE_DEADLINE_NS", raising=False)
    else:
        monkeypatch.setenv("ROBOT_APLUS_SOURCE_DEADLINE_NS", runtime_deadline)
    monkeypatch.setattr(runner, "load_benchmark_plan", lambda _: plan)
    monkeypatch.setattr(runner, "validate_plan_current", lambda *_: None)
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    with pytest.raises(runner.BenchmarkPlanError, match=reason):
        runner.execute_plan(
            plan_path, workspace_root=tmp_path, max_episodes=1,
            external_timeout_s=60.0, dry_run=False, confirm_motion=True,
        )
    assert not (tmp_path / "attempts.jsonl").exists()
    assert not (tmp_path / "ai/evidence/.navigation-benchmark-runtime.lock").exists()
