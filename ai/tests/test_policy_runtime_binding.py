"""Offline tests for the proposed policy runtime binding."""
from pathlib import Path

import pytest
import yaml

from robot_aplus_rl import navigation_benchmark_plan as plan_module
from run_navigation_benchmark import _command
import verify_navigation_safety as verifier


PROFILE = {
    "nav2_composed": True,
    "dds_profile_sha256": "a" * 64,
    "software_render_threads": 2,
    "policy_goal_approach_tolerance_m": 0.15,
}


class PassedGuard(Exception):
    """Raised before source capture or any simulator work."""


@pytest.mark.parametrize("method", ["ppo", "sac"])
@pytest.mark.parametrize("override", [
    {},
    {"nav2_composed": False},
    {"software_render_threads": 0},
    {"policy_goal_approach_tolerance_m": None},
    {"policy_goal_approach_tolerance_m": 0.16},
])
def test_command_and_live_verifier_guard(tmp_path, monkeypatch, method, override):
    checkpoint = tmp_path / "test.zip"
    checkpoint.write_bytes(b"offline test fixture")
    manifest = tmp_path / "manifest.yaml"
    nav2 = tmp_path / "nav2.yaml"
    entry = {"method": method, "scenario_id": "test", "entry_id": "id", "split": "held_out_test"}
    plan = {
        "workspace_root": str(tmp_path),
        "_plan_path": str(tmp_path / "plan.json"),
        "config_paths": {"scenario_manifest": str(manifest), "nav2_params": str(nav2)},
        "plan_sha256": "simulated-plan-identity",
        "policy_runtime_profile": PROFILE,
        "entries": [entry],
        "checkpoints": {method: {"path": str(checkpoint), "sha256": plan_module.sha256_file(checkpoint)}},
    }
    output = tmp_path / "output"
    args = vars(verifier.build_parser().parse_args(_command(plan, entry, output)[2:]))
    assert {key: args[key] for key in PROFILE if key != "dds_profile_sha256"} == {key: value for key, value in PROFILE.items() if key != "dds_profile_sha256"}
    monkeypatch.setattr(verifier, "load_benchmark_plan", lambda _: plan)
    monkeypatch.setattr(verifier, "validate_plan_current", lambda *_: None)

    def stop_before_runtime(_):
        raise PassedGuard

    monkeypatch.setattr(verifier, "capture_runtime_source_identity", stop_before_runtime)
    with pytest.raises(
        plan_module.BenchmarkPlanError if override else PassedGuard,
        match="differ from the frozen profile" if override else None,
    ):
        verifier.run(
            manifest, entry["scenario_id"], output,
            pulse_duration_s=0.0, pulse_linear_mps=0.0, pulse_angular_radps=0.0,
            algorithm=args["algorithm"], checkpoint=args["checkpoint"],
            expected_sha256=args["expected_sha256"],
            benchmark_plan_path=args["benchmark_plan"], benchmark_entry_id=args["benchmark_entry_id"],
            qualification_scan_hz=args["qualification_scan_hz"],
            episode_timeout_sim_s=args["episode_timeout_sim_s"],
            policy_max_linear_mps=args["policy_max_linear_mps"],
            policy_max_angular_radps=args["policy_max_angular_radps"],
            benchmark_navigation=True, navigation_episode=True,
            amcl_goal_assistance_enabled=True, nav2_params_file=nav2,
            **{**{key: value for key, value in PROFILE.items() if key != "dds_profile_sha256"}, **override},
        )
    assert not output.exists()


def test_rehashed_plan_cannot_override_protocol_profile(tmp_path):
    protocol = tmp_path / "protocol.yaml"
    protocol.write_text(yaml.safe_dump({
        "benchmark": {"methods": ["PPO", "SAC"], "policy_runtime_profile": PROFILE},
    }))
    body = {
        "workspace_root": str(tmp_path),
        "config_paths": {"protocol": str(protocol)},
        "config_sha256": {"protocol": plan_module.sha256_file(protocol)},
        "methods": ["ppo", "sac"],
        "policy_runtime_profile": {**PROFILE, "policy_goal_approach_tolerance_m": 0.17},
        "entries": [
            {"entry_id": method, "method": method, "scenario_id": "test"}
            for method in ("ppo", "sac")
        ],
    }
    body["schedule_sha256"] = plan_module.digest(body["entries"])
    plan_path = tmp_path / "plan.json"
    plan_path.write_text(plan_module.canonical_bytes({**body, "plan_sha256": plan_module.digest(body)}).decode())
    plan = plan_module.load_benchmark_plan(plan_path)
    with pytest.raises(plan_module.BenchmarkPlanError, match="differs from the frozen protocol"):
        plan_module.validate_plan_current(plan, tmp_path)


def test_frozen_dds_binding_refuses_modified_bytes_before_changing_env(tmp_path):
    profile_file = tmp_path / "profile.xml"
    profile_file.write_bytes(b"original profile")
    expected = plan_module.sha256_file(profile_file)
    environment = {"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    receipt = verifier.bind_frozen_dds_profile(environment, profile_file, expected)
    assert receipt == {
        "profile_sha256": expected, "discovery": "SYSTEM_DEFAULT", "builtin_transports": "UDPv4",
    }
    assert environment["FASTRTPS_DEFAULT_PROFILES_FILE"] == str(profile_file)
    assert environment["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "SYSTEM_DEFAULT"
    assert environment["FASTDDS_BUILTIN_TRANSPORTS"] == "UDPv4"
    profile_file.write_bytes(b"modified profile")
    unchanged = {}
    with pytest.raises(ValueError, match="installed Fast DDS profile differs"):
        verifier.bind_frozen_dds_profile(unchanged, profile_file, expected)
    assert unchanged == {}


@pytest.mark.parametrize("method", ["ppo", "sac"])
def test_ingestion_profile_requires_matching_dds_hash(method):
    plan = {"policy_runtime_profile": PROFILE}
    plan_module.validate_policy_runtime_profile(plan, method, PROFILE)
    with pytest.raises(plan_module.BenchmarkPlanError, match="differ from the frozen profile"):
        plan_module.validate_policy_runtime_profile(plan, method, {**PROFILE, "dds_profile_sha256": None})



def test_policy_profile_requires_the_exact_frozen_lifecycle_requirements(tmp_path):
    path = tmp_path / plan_module.LIFECYCLE_REQUIREMENTS
    path.parent.mkdir(parents=True)
    path.write_text("lifecycle_library_sha256: pinned")
    role = "lifecycle_requirements"
    plan = {
        "policy_runtime_profile": PROFILE,
        "config_paths": {role: str(path)},
        "config_sha256": {role: plan_module.sha256_file(path)},
    }
    assert plan_module.frozen_lifecycle_requirements(plan, tmp_path) == path
    for changed in ({**plan, "config_paths": {}},
                    {**plan, "config_paths": {role: str(tmp_path / "substituted.yaml")}}):
        with pytest.raises(plan_module.BenchmarkPlanError, match="lifecycle requirements differ"):
            plan_module.frozen_lifecycle_requirements(changed, tmp_path)
    path.write_text("lifecycle_library_sha256: different")
    with pytest.raises(plan_module.BenchmarkPlanError, match="lifecycle requirements differ"):
        plan_module.frozen_lifecycle_requirements(plan, tmp_path)


def test_exact_profile_validation_reaches_loader_before_output(tmp_path, monkeypatch):
    from robot_aplus_rl import nav2_runtime_dependencies as dependencies

    output = tmp_path / "output"
    checkpoint = tmp_path / "test.zip"
    checkpoint.write_bytes(b"offline test fixture")
    monkeypatch.setattr(verifier, "capture_runtime_source_identity", lambda _: {})
    monkeypatch.setattr(verifier, "_load_navigation_protocol", lambda _: ({}, {}))
    checked_paths = []

    def reject_loader(path):
        checked_paths.append(path)
        raise dependencies.Nav2RuntimeError("unqualified lifecycle")

    monkeypatch.setattr(dependencies, "verify_navigation_runtime_dependencies", reject_loader)
    settings = dict(
        algorithm="sac", checkpoint=checkpoint, expected_sha256=plan_module.sha256_file(checkpoint),
        benchmark_navigation=True, navigation_episode=True, nav2_composed=True,
        amcl_goal_assistance_enabled=True, software_render_threads=2, qualification_scan_hz=30,
        policy_max_linear_mps=0.07, policy_max_angular_radps=0.15,
        policy_goal_approach_tolerance_m=0.15, validation_dds_profile_sha256="a" * 64,
    )
    with pytest.raises(ValueError, match="matched full PPO/SAC validation profile"):
        verifier.run(tmp_path / "manifest", "validation-case", output,
                     **{**settings, "benchmark_plan_path": tmp_path / "heldout.json"})
    assert checked_paths == []
    with pytest.raises(dependencies.Nav2RuntimeError, match="unqualified lifecycle"):
        verifier.run(tmp_path / "manifest", "validation-case", output, **settings)
    assert checked_paths == [verifier.REPOSITORY_ROOT / plan_module.LIFECYCLE_REQUIREMENTS]
    assert not output.exists()
