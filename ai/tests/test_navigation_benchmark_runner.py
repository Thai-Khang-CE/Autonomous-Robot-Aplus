from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import run_navigation_benchmark as runner


def _fake_plan(tmp_path: Path) -> tuple[Path, dict]:
    plan_path = tmp_path / "benchmark_plan.json"
    entry = {
        "entry_id": "001-nav2-open-00",
        "scenario_id": "open-00",
        "method": "nav2",
        "split": "held_out_test",
    }
    plan = {
        "workspace_root": str(tmp_path),
        "protocol_status": "user_authorized_working_protocol",
        "plan_sha256": "a" * 64,
        "config_paths": {
            "scenario_manifest": str(tmp_path / "manifest.yaml"),
            "nav2_params": str(tmp_path / "nav2.yaml"),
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
        ("PASS", "safety_abort", 0, ("FAIL", "safety_abort_requires_review", True)),
        ("PASS", "success", 1, ("FAIL", "safety_abort_requires_review", True)),
        ("FAIL", "safety_abort", 0, ("FAIL", "runner_result_not_PASS", False)),
    ],
)
def test_safety_abort_and_watchdog_expiration_require_review(
    runner_status, outcome, expiration_count, expected
):
    assert runner._classify_attempt(runner_status, outcome, expiration_count) == expected


@pytest.mark.parametrize("method", ["nav2", "ppo"])
def test_benchmark_command_uses_episode_owned_abort_monitor(method, tmp_path: Path):
    _, plan = _fake_plan(tmp_path)
    entry = dict(plan["entries"][0], method=method)
    if method == "ppo":
        import hashlib
        checkpoint = tmp_path / "ppo.zip"
        checkpoint.write_bytes(b"frozen")
        plan["checkpoints"] = {"ppo": {
            "path": str(checkpoint),
            "sha256": hashlib.sha256(checkpoint.read_bytes()).hexdigest(),
        }}
    command = runner._command({**plan, "_plan_path": str(tmp_path / "plan.json")},
                              entry, tmp_path / "run")
    assert "--navigation-episode" in command
    assert "--exercise-external-abort-guard" not in command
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
