from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path

import pytest
import yaml

from robot_aplus_rl.benchmark_result_ingestion import (
    IngestionError,
    _heldout_coverage,
    _nav2_parameter_reference,
    _validate_grouped_timeline,
    _validate_tf_clock_pairs,
    ingest_navigation_runs,
    write_ingestion_outputs,
)


BOOT = "synthetic-boot-01"
SUPERVISOR_PID = 101
WATCHDOG_PID = 202
SUPERVISOR_GID = "supervisor-gid-01"


def _write_json(path: Path, value: object) -> None:
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def _write_jsonl(path: Path, rows: list[dict[str, object]]) -> None:
    path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")


def _write_csv(path: Path, headers: list[str], rows: list[list[object]]) -> None:
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(headers)
        writer.writerows(rows)


def _configuration(root: Path) -> dict[str, object]:
    config = root / "ai" / "configs" / "navigation_benchmark"
    config.mkdir(parents=True)
    world = root / "src" / "robot_aplus_simulation" / "worlds" / "test_world.sdf"
    world.parent.mkdir(parents=True)
    world.write_text("<sdf version='1.9'><world name='test'/></sdf>\n", encoding="utf-8")
    world_sha = hashlib.sha256(world.read_bytes()).hexdigest()
    scenario = {
        "scenario_id": "open-validation-00-00",
        "layout_id": "open-validation-00",
        "category": "open",
        "split": "validation",
        "world_sha256": world_sha,
        "world_file": "worlds/test_world.sdf",
        "scenario_seed": 10,
        "start_pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        "goal_pose": {"x": 1.0, "y": 0.0},
        "feasible_reference_path_m": 1.0,
        "goal_tolerance_m": 0.25,
        "timeout_sim_s": 5.0,
    }
    manifest_path = config / "scenario_manifest.runtime_v4.yaml"
    protocol_path = config / "experiment_protocol.yaml"
    runtime_contract_path = config / "runtime_contract.v4.yaml"
    policy_path = config / "policy_manifest.runtime_v4.yaml"
    manifest_path.write_text(yaml.safe_dump({
        "protocol": "ai/configs/navigation_benchmark/experiment_protocol.yaml",
        "runtime_contract": "ai/configs/navigation_benchmark/runtime_contract.v4.yaml",
        "scenarios": [scenario],
    }, sort_keys=False),
                             encoding="utf-8")
    manifest_sha = hashlib.sha256(manifest_path.read_bytes()).hexdigest()

    checkpoint = root / "checkpoints" / "ppo.zip"
    checkpoint.parent.mkdir(parents=True)
    checkpoint.write_bytes(b"synthetic frozen checkpoint")
    checkpoint_sha = hashlib.sha256(checkpoint.read_bytes()).hexdigest()
    policy_path.write_text(yaml.safe_dump({
        "action_contract": {
            "deployment_linear_max_mps": 0.02,
            "deployment_angular_max_radps": 0.04,
        },
        "timing": {"lidar_rate_sim_hz": 30},
        "checkpoints": [{
            "algorithm": "ppo", "path": str(checkpoint), "sha256": checkpoint_sha,
        }],
    }, sort_keys=False), encoding="utf-8")
    protocol_path.write_text(yaml.safe_dump({
        "protocol_version": "synthetic-draft",
        "official_capstone_acceptance_specification": "unverified",
        "benchmark": {
            "scenario_manifest": "ai/configs/navigation_benchmark/scenario_manifest.runtime_v4.yaml",
            "scenario_manifest_sha256": manifest_sha,
            "held_out_test_scenario_list_sha256": hashlib.sha256(b"[]").hexdigest(),
            "policy_manifest": "ai/configs/navigation_benchmark/policy_manifest.runtime_v4.yaml",
            "runtime_contract": "ai/configs/navigation_benchmark/runtime_contract.v4.yaml",
            "common_evaluation_caps": {"linear_mps": 0.02, "angular_radps": 0.04},
        },
        "simulation_sensor_timing": {
            "qualification_lidar_update_rate_hz": 30,
            "qualification_rate_relative_tolerance": 0.1,
            "maximum_sensor_age_wall_s": 0.3,
        },
        "episode": {
            "goal_hold_duration_sim_s": 1.0,
            "stopped_linear_velocity_threshold_mps": 0.003,
            "stopped_angular_velocity_threshold_radps": 0.005,
        },
    }, sort_keys=False), encoding="utf-8")
    contract_path = config / "runtime_contract.v4.yaml"
    contract_path.write_text(yaml.safe_dump({
        "action": {"currently_qualified_policy_caps": {
            "linear_mps": 0.02, "angular_radps": 0.04,
        }},
        "sensors": {"rate_sim_hz": 30, "laser_samples": 360},
        "safety": {"watchdog_wall_s": 0.3, "stop_acceptance_wall_s": 0.85},
    }, sort_keys=False), encoding="utf-8")
    library = root / "libcommand_watchdog.so"
    library.write_bytes(b"synthetic mapped watchdog library")
    return {
        "root": root,
        "manifest": manifest_path,
        "policy_manifest": policy_path,
        "protocol": protocol_path,
        "runtime_contract": contract_path,
        "world_sha": world_sha,
        "manifest_sha": manifest_sha,
        "checkpoint": checkpoint,
        "checkpoint_sha": checkpoint_sha,
        "library": library,
        "library_sha": hashlib.sha256(library.read_bytes()).hexdigest(),
    }



def _configuration_with_c2_source_protocol(root: Path) -> dict[str, object]:
    config = _configuration(root)
    manifest_path = config["manifest"]
    protocol_path = config["protocol"]
    source_protocol_path = root / "ai/configs/navigation_benchmark/experiment_protocol.source.yaml"
    c2_protocol_path = root / "ai/configs/navigation_benchmark/experiment_protocol.c2.yaml"

    manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
    source_protocol_ref = source_protocol_path.relative_to(root).as_posix()
    manifest["protocol"] = source_protocol_ref
    manifest_path.write_text(yaml.safe_dump(manifest, sort_keys=False), encoding="utf-8")
    manifest_sha = hashlib.sha256(manifest_path.read_bytes()).hexdigest()
    config["manifest_sha"] = manifest_sha

    source_protocol = yaml.safe_load(protocol_path.read_text(encoding="utf-8"))
    source_protocol["benchmark"]["scenario_manifest_sha256"] = manifest_sha
    source_protocol_path.write_text(
        yaml.safe_dump(source_protocol, sort_keys=False), encoding="utf-8"
    )
    source_protocol_sha = hashlib.sha256(source_protocol_path.read_bytes()).hexdigest()

    c2_protocol = yaml.safe_load(yaml.safe_dump(source_protocol, sort_keys=False))
    c2_protocol["benchmark"]["scenario_manifest_source_protocol"] = source_protocol_ref
    c2_protocol["benchmark"]["scenario_manifest_source_protocol_sha256"] = source_protocol_sha
    c2_protocol_path.write_text(
        yaml.safe_dump(c2_protocol, sort_keys=False), encoding="utf-8"
    )
    config["protocol"] = c2_protocol_path
    return config



def test_timeout_goal_hold_requirement_is_not_mistaken_for_observed_dwell(tmp_path: Path):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config, "timeout-with-configured-hold", outcome="timeout")
    result_path = run / "result.json"
    result = json.loads(result_path.read_text(encoding="utf-8"))
    result["episode"]["goal_hold_sim_s"] = 1.0
    _write_json(result_path, result)

    ingested = ingest_navigation_runs(
        [run],
        workspace_root=tmp_path,
        scenario_manifest=config["manifest"],
        policy_manifest=config["policy_manifest"],
        protocol=config["protocol"],
        runtime_contract=config["runtime_contract"],
        expected_split="validation",
    )

    assert ingested["episode_rows"][0]["outcome"] == "timeout"

def test_c2_protocol_accepts_manifest_pinned_source_protocol(tmp_path: Path):
    from robot_aplus_rl.benchmark_result_ingestion import _load_frozen_config

    config = _configuration_with_c2_source_protocol(tmp_path)
    frozen = _load_frozen_config(
        tmp_path,
        config["manifest"],
        config["policy_manifest"],
        config["protocol"],
        config["runtime_contract"],
    )
    assert frozen["protocol_path"] == config["protocol"].resolve()


def test_c2_protocol_rejects_changed_manifest_source_protocol(tmp_path: Path):
    from robot_aplus_rl.benchmark_result_ingestion import (
        IngestionError,
        _load_frozen_config,
    )

    config = _configuration_with_c2_source_protocol(tmp_path)
    source_protocol_path = tmp_path / "ai/configs/navigation_benchmark/experiment_protocol.source.yaml"
    source_protocol_path.write_text(
        source_protocol_path.read_text(encoding="utf-8") + "# changed after freeze\\n",
        encoding="utf-8",
    )
    with pytest.raises(IngestionError, match="pinned source protocol"):
        _load_frozen_config(
            tmp_path,
            config["manifest"],
            config["policy_manifest"],
            config["protocol"],
            config["runtime_contract"],
        )

def _make_run(root: Path, config: dict[str, object], name: str = "run",
              outcome: str = "success") -> Path:
    run = root / "evidence" / name
    run.mkdir(parents=True)
    scenario_id = "open-validation-00-00"
    if outcome == "success":
        elapsed, start_sim, path_length, goal_distance, hold = 2.0, 1.0, 0.3, 0.2, 1.0
        terminal_event, terminal_sim, terminal_episode = "estop_request", 3.0, "success"
        time_to_goal = 2.0
    elif outcome == "collision":
        elapsed, start_sim, path_length, goal_distance, hold = 1.0, 1.0, 0.2, 0.8, 0.0
        terminal_event, terminal_sim, terminal_episode = "estop_request", 2.0, "collision"
        time_to_goal = None
    elif outcome == "timeout":
        elapsed, start_sim, path_length, goal_distance, hold = 5.0, 1.0, 0.4, 1.2, 0.0
        terminal_event, terminal_sim, terminal_episode = "episode_timeout", 6.0, "timeout"
        time_to_goal = None
    elif outcome == "safety_abort":
        elapsed, start_sim, path_length, goal_distance, hold = 2.0, 1.0, 0.25, 0.75, 0.0
        terminal_event, terminal_sim, terminal_episode = "estop_request", 3.0, "safety_abort"
        time_to_goal = None
    else:
        raise ValueError(outcome)

    result = {
        "result": "PASS",
        "scenario_id": scenario_id,
        "boot_id": BOOT,
        "qualification_scan_hz": 30,
        "navigation_method": "PPO",
        "manifest_sha256": config["manifest_sha"],
        "world_sha256": config["world_sha"],
        "policy": {
            "algorithm": "ppo",
            "checkpoint": str(config["checkpoint"]),
            "checkpoint_sha256": config["checkpoint_sha"],
            "qualification_caps": {"linear_mps": 0.02, "angular_radps": 0.04},
            "worker_identity": {"pid": 303, "boot": BOOT},
        },
        "arm": {"supervisor_accepted": True, "gazebo_accepted": True, "epoch": 0},
        "supervisor_owner": {
            "pid": SUPERVISOR_PID, "start_ticks": "start-101", "boot": BOOT,
            "gid": SUPERVISOR_GID,
        },
        "ros_final_publishers": [{
            "node": "command_safety_supervisor",
            "type": config.get("final_command_type", "geometry_msgs/msg/Twist"),
            "gid": SUPERVISOR_GID,
        }],
        "ros_final_bridge_subscribers": [{
            "node": "qualification_command_bridge",
            "type": config.get("final_command_type", "geometry_msgs/msg/Twist"),
            "gid": "bridge-gid-01",
        }],
        "watchdog_trace_completion": {
            "verified": True, "forced_teardown": False,
            "process_id": WATCHDOG_PID, "boot_id": BOOT,
        },
        "stop_metrics": {
            "stop_gazebo_wall_s": 0.1, "stop_odom_wall_s": 0.12,
            "final_odom_mps": 0.0, "final_odom_radps": 0.0,
        },
        "nonzero_final_commands_after_terminal": 0,
        "start_pose_world": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        "goal_pose_world": {"x": 1.0, "y": 0.0},
        "goal_reached": outcome == "success",
        "goal_completion_status": "success" if outcome == "success" else "not_reached",
        "episode": {
            "outcome": outcome,
            "start_sim_time_s": start_sim,
            "elapsed_sim_s": elapsed,
            "path_length_m": path_length,
            "goal_distance_m": goal_distance,
            "goal_hold_sim_s": hold,
            "goal_tolerance_m": 0.25,
            "timeout_sim_s": 5.0,
            "time_to_goal_sim_s": time_to_goal,
        },
    }
    source_identity = {
        "clock": "CLOCK_MONOTONIC", "boot_id": BOOT,
        "captured_monotonic_ns": 10_000_000_000,
        "capture_phase": "before_simulator_launch",
        "git_head": "8d421dd0944b6ee0d47b216ff4b2f2617ccaa158",
        "source_paths": ["ai/configs", "ai/src", "ai/scripts", "src"],
        "source_file_count": 1,
        "source_files": [{"path": "ai/src/test_runtime.py", "sha256": "a" * 64}],
        "working_tree_source_sha256": "b" * 64, "dirty_patch_sha256": "c" * 64,
        "source_status_sha256": "d" * 64, "tracked_patch_sha256": "e" * 64,
        "source_tree_dirty": True,
    }
    result["source_identity"] = source_identity
    _write_json(run / "source_identity.json", source_identity)
    _write_json(run / "result.json", result)
    _write_json(run / "supervisor_identity.json", {
        "pid": SUPERVISOR_PID, "start_ticks": "start-101", "boot": BOOT,
        "gid": SUPERVISOR_GID,
    })
    _write_json(run / "loaded_plugin_identity.json", {
        "process_identity": {"pid": WATCHDOG_PID},
        "mapped_library_path": str(config["library"]),
        "mapped_library_sha256": config["library_sha"],
    })
    watchdog = [
        {"event": "configure", "sequence": 1, "clock": "CLOCK_MONOTONIC",
         "boot_id": BOOT, "pid": WATCHDOG_PID, "epoch": 0, "monotonic_ns": 10_000_000_000,
         "sim_ns": 0, "state": "awaiting_command", "command_age_ms": -1},
        {"event": "armed", "sequence": 2, "clock": "CLOCK_MONOTONIC",
         "boot_id": BOOT, "pid": WATCHDOG_PID, "epoch": 0, "monotonic_ns": 11_000_000_000,
         "sim_ns": round(start_sim * 1e9), "state": "armed", "command_age_ms": -1},
        {"event": "command_receive", "sequence": 3, "clock": "CLOCK_MONOTONIC",
         "boot_id": BOOT, "pid": WATCHDOG_PID, "epoch": 0, "monotonic_ns": 12_000_000_000,
         "sim_ns": round((start_sim + 0.5) * 1e9), "state": "active", "command_age_ms": 50},
        {"event": terminal_event, "sequence": 4, "clock": "CLOCK_MONOTONIC",
         "boot_id": BOOT, "pid": WATCHDOG_PID, "epoch": 0,
         "monotonic_ns": 13_000_000_000, "sim_ns": round(terminal_sim * 1e9),
         "state": "episode_timeout" if outcome == "timeout" else "emergency_stop",
         "command_age_ms": -1},
    ]
    _write_jsonl(run / "watchdog.jsonl", watchdog)
    _write_json(run / "watchdog.jsonl.summary.json", {
        "pid": WATCHDOG_PID, "boot_id": BOOT, "written_through_sequence": 4,
        "dropped": 0, "writer_joined": True,
    })
    supervisor = [
        {"event": "runtime_source_provenance", "pid": SUPERVISOR_PID, "boot_id": BOOT,
         "supervisor_source_sha256": "a" * 64, "monotonic_ns": 11_100_000_000},
        {"event": "arm_transition", "pid": SUPERVISOR_PID, "boot_id": BOOT,
         "epoch": 0, "accepted": True, "monotonic_ns": 11_200_000_000},
        {"event": "timer_start", "sequence": 1, "clock": "CLOCK_MONOTONIC",
         "pid": SUPERVISOR_PID, "boot_id": BOOT, "monotonic_ns": 11_900_000_000},
        {"event": "cmd_vel_publish_call", "sequence": 1, "timer_sequence": 1,
         "clock": "CLOCK_MONOTONIC", "pid": SUPERVISOR_PID, "boot_id": BOOT,
         "linear_x": 0.02, "angular_z": 0.0, "monotonic_ns": 12_000_000_000},
        {"event": "cmd_vel_publish_return", "sequence": 1, "timer_sequence": 1,
         "clock": "CLOCK_MONOTONIC", "pid": SUPERVISOR_PID, "boot_id": BOOT,
         "linear_x": 0.02, "angular_z": 0.0, "monotonic_ns": 12_000_000_001},
        {"event": "supervisor_decision", "sequence": 1, "pid": SUPERVISOR_PID,
         "boot_id": BOOT, "clock": "CLOCK_MONOTONIC", "epoch": 0,
         "candidate_created_at": 11.3, "output_linear": 0.02, "output_angular": 0.0,
         "reason": "forwarded", "monotonic_ns": 12_000_000_002},
        {"event": "timer_end", "sequence": 1, "clock": "CLOCK_MONOTONIC",
         "pid": SUPERVISOR_PID, "boot_id": BOOT, "monotonic_ns": 12_000_000_003},
        {"event": "downstream_status", "pid": WATCHDOG_PID, "boot_id": BOOT,
         "state": "active", "monotonic_ns": 12_100_000_000},
    ]
    _write_jsonl(run / "supervisor.jsonl", supervisor)
    _write_json(run / "supervisor.jsonl.summary.json", {
        "pid": SUPERVISOR_PID, "boot_id": BOOT, "written": len(supervisor),
        "dropped": 0, "completed": True, "error": None,
    })
    _write_json(run / "simulation.cleanup.json", {"remaining_live_members": []})

    _write_jsonl(run / "worker.jsonl", [
        {"event": "policy_feedback_decision", "pid": 303, "boot_id": BOOT,
         "clock": "CLOCK_MONOTONIC", "tick_started_monotonic_ns": 11_300_000_000,
         "clock_epoch": 0, "monotonic_ns": 11_300_000_001},
        {"event": "policy_candidate", "pid": 303, "boot_id": BOOT,
         "clock": "CLOCK_MONOTONIC", "tick_started_monotonic_ns": 11_300_000_000,
         "candidate_created_at": 11.3, "linear_x": 0.02, "angular_z": 0.0,
         "monotonic_ns": 11_300_000_002},
    ])
    _write_json(run / "worker.jsonl.summary.json", {
        "pid": 303, "boot_id": BOOT, "written": 2, "dropped": 0,
        "completed": True, "error": None,
    })
    _write_csv(run / "policy_candidates.csv", [
        "receipt_wall", "created_monotonic_s", "linear_x", "angular_z",
        "created_monotonic_ns",
    ], [[12.0, 11.3, 0.02, 0.0, 11_300_000_000]])
    _write_csv(run / "episode_trajectory.csv", [
        "receipt_monotonic_s", "simulation_time_s", "gt_x_m", "gt_y_m", "gt_yaw_rad",
        "odom_linear_mps", "odom_angular_radps", "goal_distance_m", "goal_hold_sim_s",
        "path_length_m", "outcome",
    ], [
        [12.0, start_sim, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, "running"],
        [13.0, start_sim + elapsed, 0.8, 0.0, 0.0, 0.0, 0.0, goal_distance, hold,
         path_length, terminal_episode],
    ])
    _write_csv(run / "final_commands.csv", ["receipt_wall", "linear_x", "angular_z"], [
        [12.5, 0.02, 0.0], [13.1, 0.0, 0.0],
    ])
    _write_csv(run / "gazebo_trajectory.csv", [
        "receipt_wall", "source_wall", "sim_time_s", "epoch", "state",
        "wheel_targets_zero", "x", "y", "yaw",
    ], [
        [12.0, 12.0, start_sim, 0, "armed", "False", 0.0, 0.0, 0.0],
        [13.1, 13.1, start_sim + elapsed, 0, "emergency_stop", "True", 0.8, 0.0, 0.0],
    ])
    _write_csv(run / "odometry_samples.csv", [
        "receipt_wall", "odometry_sim_time_s", "x", "y", "yaw", "linear_mps", "angular_radps",
    ], [[12.0, start_sim, 0.0, 0.0, 0.0, 0.0, 0.0],
        [13.1, start_sim + elapsed, 0.8, 0.0, 0.0, 0.0, 0.0]])
    scan_count = round(elapsed * 30)
    _write_csv(run / "scan_samples.csv", ["receipt_wall", "scan_sim_time_s", "ray_count"],
               [[12.0 + i * 0.9 / scan_count, start_sim + i / 30.0, 360]
                for i in range(scan_count + 1)])
    _write_csv(run / "clock_samples.csv", ["receipt_wall", "simulation_time_s"],
               [[12.0, start_sim], [12.9, start_sim + elapsed - 0.1]])
    _write_csv(run / "tf_samples.csv", ["receipt_wall", "tf_sim_time_s"],
               [[12.0, start_sim], [13.1, start_sim + elapsed]])
    _write_csv(run / "tf_pair_samples.csv", [
        "receipt_wall", "parent_frame", "child_frame", "transform_sim_time_s",
        "clock_sim_time_s", "clock_minus_transform_s",
    ], [[12.0, "odom", "base_footprint", start_sim, start_sim, 0.0],
        [13.1, "odom", "base_footprint", start_sim + elapsed,
         start_sim + elapsed, 0.0]])
    _write_csv(run / "readiness_timeline.csv", [
        "monotonic_wall_s", "phase", "clock_sim_s", "scan_sim_s", "odom_sim_s",
        "latest_tf_stamp_diagnostic_s", "watchdog_source_wall_s", "watchdog_sim_s",
        "watchdog_source_age_ms", "clock_minus_watchdog_sim_s", "failures",
    ], [[11.2, "armed", start_sim, start_sim, start_sim, start_sim, 11.2,
         start_sim, 0.0, 0.0, ""]])
    _write_csv(run / "watchdog_status.csv", ["receipt_wall", "status"], [
        [12.0, f"active wheel_targets_zero=false boot={BOOT} epoch=0 pid={WATCHDOG_PID}"],
        [13.1, f"emergency_stop wheel_targets_zero=true sim={start_sim + elapsed} "
         f"boot={BOOT} epoch=0 pid={WATCHDOG_PID}"],
    ])
    contacts = [[12.4, "/contact/wall", 0, "robot_aplus::base", "wall::body",
                 "True"]] if outcome == "collision" else []
    _write_csv(run / "contact_events.csv", [
        "receipt_monotonic_s", "topic", "pair_index", "collision_a", "collision_b",
        "unexpected_robot_contact",
    ], contacts)
    return run


def _ingest(root: Path, config: dict[str, object], runs: list[Path]):
    return ingest_navigation_runs(
        runs,
        workspace_root=root,
        scenario_manifest=config["manifest"],
        policy_manifest=config["policy_manifest"],
        protocol=config["protocol"],
        runtime_contract=config["runtime_contract"],
        expected_split="validation",
    )


@pytest.mark.parametrize("outcome", ["success", "collision", "timeout", "safety_abort"])
def test_completed_episode_outcomes_are_validated_and_aggregated(tmp_path: Path, outcome: str):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config, outcome=outcome)

    result = _ingest(tmp_path, config, [run])

    assert result["contract_status"] == "working_protocol_unratified"
    assert result["episode_rows"][0]["outcome"] == outcome
    observed_contact_count = int(outcome == "collision")
    assert result["episode_rows"][0]["collision_events"] is None
    assert result["episode_rows"][0]["observed_collision_event_count"] == observed_contact_count
    assert result["contact_observations"] == {
        "transport_completeness": "unverified",
        "observed_collision_event_count": observed_contact_count,
        "episodes_with_observed_collision": observed_contact_count,
        "episode_traces_with_observed_count": 1,
    }
    assert result["episode_rows"][0]["world_sha256"] == config["world_sha"]
    assert result["episode_rows"][0]["velocity_clamps"] is None
    assert result["episode_rows"][0]["supervisor_candidate_publish_ticks"] == 1
    assert result["episode_rows"][0]["supervisor_action_modification_ticks"] == 0
    assert result["aggregates"]["attempted_episode_count"] == 1


@pytest.mark.parametrize("outcome", ["timeout", "safety_abort"])
@pytest.mark.parametrize("contact_wall", [12.9, 13.0, 13.2])
def test_ingestion_checks_contact_against_terminal_receipt(tmp_path: Path, outcome: str, contact_wall: float):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config, outcome=outcome)
    _write_csv(run / "contact_events.csv", [
        "receipt_monotonic_s", "topic", "pair_index", "collision_a", "collision_b",
        "unexpected_robot_contact",
    ], [[contact_wall, "/contact/wall", 0, "robot_aplus::base", "wall::body", "True"]])

    if contact_wall <= 13.0:
        with pytest.raises(IngestionError, match="preterminal contact conflicts"):
            _ingest(tmp_path, config, [run])
    else:
        row, = _ingest(tmp_path, config, [run])["episode_rows"]
        assert row["outcome"] == outcome
        assert row["observed_collision_event_count"] == 1


def test_ingestion_uses_manifest_reference_for_spl(tmp_path: Path):
    config = _configuration(tmp_path)
    manifest_path = Path(config["manifest"])
    manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
    manifest["scenarios"][0]["feasible_reference_path_m"] = 0.15
    manifest_path.write_text(yaml.safe_dump(manifest), encoding="utf-8")
    config["manifest_sha"] = hashlib.sha256(manifest_path.read_bytes()).hexdigest()

    protocol_path = Path(config["protocol"])
    protocol = yaml.safe_load(protocol_path.read_text(encoding="utf-8"))
    protocol["benchmark"]["scenario_manifest_sha256"] = config["manifest_sha"]
    protocol_path.write_text(yaml.safe_dump(protocol), encoding="utf-8")

    run = _make_run(tmp_path, config, outcome="success")
    result_path = run / "result.json"
    document = json.loads(result_path.read_text(encoding="utf-8"))
    document["episode"]["feasible_reference_path_m"] = 999.0
    _write_json(result_path, document)

    result = _ingest(tmp_path, config, [run])

    assert result["episode_rows"][0]["feasible_reference_path_m"] == 0.15
    overall, = (row for row in result["aggregates"]["aggregates"] if row["category"] is None)
    assert overall["spl_eligible_episode_count"] == 1
    assert overall["spl_coverage_valid_fraction"] == 1.0
    assert overall["spl_mean"] == pytest.approx(0.5)


@pytest.mark.parametrize(("other_collision", "flag", "expected_error"), [
    ("playground_wall::body::collision", "False", "contact flag disagrees"),
    ("floor::floor_link::collision", "True", "contact flag disagrees"),
    ("wall::body::collision", "unknown", "invalid contact flag"),
])
def test_ingestion_rejects_inconsistent_contact_evidence(
    tmp_path: Path, other_collision: str, flag: str, expected_error: str,
):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    _write_csv(run / "contact_events.csv", [
        "receipt_monotonic_s", "topic", "pair_index", "collision_a", "collision_b",
        "unexpected_robot_contact",
    ], [[12.4, "/contact/wall", 0, "robot_aplus::base::collision", other_collision, flag]])
    with pytest.raises(IngestionError, match=expected_error):
        _ingest(tmp_path, config, [run])


def test_output_is_written_outside_input_and_contains_per_episode_and_aggregate_files(
    tmp_path: Path,
):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    result = _ingest(tmp_path, config, [run])
    output = tmp_path / "metrics_output"

    write_ingestion_outputs(result, output, [run])

    assert (output / "episode_metrics.csv").is_file()
    assert (output / "aggregate_metrics.json").is_file()
    assert (output / "validation_receipt.json").is_file()
    with (output / "episode_metrics.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
        assert len(rows) == 1
        assert rows[0]["supervisor_candidate_publish_ticks"] == "1"
        assert rows[0]["supervisor_action_modification_ticks"] == "0"
        assert rows[0]["velocity_clamps"] == ""
    assert (run / "result.json").is_file()


def test_explicit_infrastructure_failure_is_counted_separately(tmp_path: Path):
    config = _configuration(tmp_path)
    run = tmp_path / "evidence" / "infra"
    run.mkdir(parents=True)
    failure = {
        "event_id": "infra-01", "boot_id": BOOT,
        "reason": "simulator exited before episode start",
    }
    source_identity = {
        "clock": "CLOCK_MONOTONIC", "boot_id": BOOT,
        "captured_monotonic_ns": 10_000_000_000,
        "capture_phase": "before_simulator_launch",
        "git_head": "8d421dd0944b6ee0d47b216ff4b2f2617ccaa158",
        "source_paths": ["ai/configs", "ai/src", "ai/scripts", "src"],
        "source_file_count": 1,
        "source_files": [{"path": "ai/src/test_runtime.py", "sha256": "a" * 64}],
        "working_tree_source_sha256": "b" * 64, "dirty_patch_sha256": "c" * 64,
        "source_status_sha256": "d" * 64, "tracked_patch_sha256": "e" * 64,
        "source_tree_dirty": True,
    }
    result = {
        "result": "FAIL", "attempt_classification": "infrastructure_failure",
        "scenario_id": "open-validation-00-00", "boot_id": BOOT,
        "source_identity": source_identity,
        "navigation_method": "PPO", "manifest_sha256": config["manifest_sha"],
        "world_sha256": config["world_sha"], "policy": {
            "algorithm": "ppo", "checkpoint": str(config["checkpoint"]),
            "checkpoint_sha256": config["checkpoint_sha"],
            "qualification_caps": {"linear_mps": 0.02, "angular_radps": 0.04},
        },
        "failure_event": failure,
    }
    _write_json(run / "source_identity.json", source_identity)
    _write_json(run / "result.json", result)
    _write_json(run / "failure_event.json", failure)
    (run / "launch.log").write_text("Gazebo failed before world startup\n", encoding="utf-8")

    ingested = _ingest(tmp_path, config, [run])
    assert ingested["contact_observations"]["observed_collision_event_count"] is None

    stats = ingested["aggregates"]["aggregates"][0]
    assert stats["attempted_episode_count"] == 1
    assert stats["valid_episode_count"] == 0
    assert stats["infrastructure_failure_count"] == 1


def test_missing_raw_evidence_is_rejected(tmp_path: Path):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    (run / "scan_samples.csv").unlink()

    with pytest.raises(IngestionError, match="scan_samples.csv"):
        _ingest(tmp_path, config, [run])


def test_cross_boot_trace_is_rejected_as_stale(tmp_path: Path):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    watchdog_path = run / "watchdog.jsonl"
    rows = [json.loads(line) for line in watchdog_path.read_text().splitlines()]
    rows[-1]["boot_id"] = "different-boot"
    _write_jsonl(watchdog_path, rows)

    with pytest.raises(IngestionError, match="different boot or clock domain"):
        _ingest(tmp_path, config, [run])


def test_cross_boot_worker_trace_is_rejected_as_stale(tmp_path: Path):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    worker_path = run / "worker.jsonl"
    rows = [json.loads(line) for line in worker_path.read_text().splitlines()]
    rows[0]["boot_id"] = "different-boot"
    _write_jsonl(worker_path, rows)

    with pytest.raises(IngestionError, match="worker trace contains stale"):
        _ingest(tmp_path, config, [run])


@pytest.mark.parametrize("localization_thread", [303, 304, None])
def test_worker_trace_timestamp_order_follows_producer(tmp_path: Path, localization_thread):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    worker_path = run / "worker.jsonl"
    rows = [json.loads(line) for line in worker_path.read_text().splitlines()]
    for row in rows:
        row["tid"] = 303
    rows.insert(1, {"event": "localization_input_record", "pid": 303, "boot_id": BOOT,
                    "clock": "CLOCK_MONOTONIC", "tid": localization_thread,
                    "monotonic_ns": 11_307_000_002})
    _write_jsonl(worker_path, rows)
    summary_path = run / "worker.jsonl.summary.json"
    summary = json.loads(summary_path.read_text())
    _write_json(summary_path, {**summary, "written": len(rows)})

    if localization_thread == 304:
        assert len(_ingest(tmp_path, config, [run])["episode_rows"]) == 1
    else:
        with pytest.raises(IngestionError, match="worker trace monotonic_ns rewinds"):
            _ingest(tmp_path, config, [run])


def test_final_command_outside_frozen_action_limit_is_rejected(tmp_path: Path):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    _write_csv(run / "final_commands.csv", ["receipt_wall", "linear_x", "angular_z"], [
        [12.5, 0.03, 0.0], [13.1, 0.0, 0.0],
    ])

    with pytest.raises(IngestionError, match="final linear command exceeds"):
        _ingest(tmp_path, config, [run])


def test_duplicate_policy_scenario_identity_is_rejected(tmp_path: Path):
    config = _configuration(tmp_path)
    first = _make_run(tmp_path, config, name="run-a")
    second = _make_run(tmp_path, config, name="run-b")

    with pytest.raises(IngestionError, match="duplicate episode"):
        _ingest(tmp_path, config, [first, second])


def test_inconsistent_frozen_action_caps_block_ingestion(tmp_path: Path):
    config = _configuration(tmp_path)
    protocol_path = config["protocol"]
    protocol = yaml.safe_load(protocol_path.read_text())
    protocol["benchmark"]["common_evaluation_caps"]["linear_mps"] = 0.07
    protocol_path.write_text(yaml.safe_dump(protocol), encoding="utf-8")
    run = _make_run(tmp_path, config)

    with pytest.raises(IngestionError, match="action-cap mismatch"):
        _ingest(tmp_path, config, [run])


def test_unknown_goal_outcome_cannot_be_inferred_from_robot_movement(tmp_path: Path):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    result = json.loads((run / "result.json").read_text())
    result.pop("episode")
    result["goal_reached"] = True
    _write_json(run / "result.json", result)

    with pytest.raises(IngestionError, match="missing episode metrics"):
        _ingest(tmp_path, config, [run])


def test_scan_rate_mismatch_is_rejected(tmp_path: Path):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    result = json.loads((run / "result.json").read_text())
    result["qualification_scan_hz"] = 20
    _write_json(run / "result.json", result)
    with pytest.raises(IngestionError, match="LiDAR rate"):
        _ingest(tmp_path, config, [run])


def test_scan_ray_count_mismatch_is_rejected(tmp_path: Path):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    scan_path = run / "scan_samples.csv"
    with scan_path.open(newline="") as stream:
        rows = list(csv.reader(stream))
    rows[-1][-1] = "359"
    with scan_path.open("w", newline="") as stream:
        csv.writer(stream).writerows(rows)
    with pytest.raises(IngestionError, match="ray count"):
        _ingest(tmp_path, config, [run])


def test_result_and_terminal_trajectory_goal_metrics_must_agree(tmp_path: Path):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config, outcome="success")
    trajectory_path = run / "episode_trajectory.csv"
    with trajectory_path.open(newline="") as stream:
        rows = list(csv.reader(stream))
    rows[-1][7] = "0.1"
    with trajectory_path.open("w", newline="") as stream:
        csv.writer(stream).writerows(rows)
    with pytest.raises(IngestionError, match="goal distance disagrees"):
        _ingest(tmp_path, config, [run])


@pytest.mark.parametrize(("elapsed", "goal_time", "terminal_sim", "error"), [
    (5.0, 5.0, 6.0, "success outcome reached the frozen simulation deadline"),
    (5.001, 5.001, 6.001, "success outcome reached the frozen simulation deadline"),
    (2.0, 1.99, 3.0, "success time to goal disagrees with terminal elapsed time"),
    (4.95, 4.95, 6.0, "success trajectory reached the frozen simulation deadline"),
])
def test_success_deadline_and_time_to_goal_match_runtime(
    tmp_path: Path, elapsed: float, goal_time: float, terminal_sim: float, error: str,
):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config, outcome="success")
    result_path = run / "result.json"
    result = json.loads(result_path.read_text(encoding="utf-8"))
    result["episode"].update(elapsed_sim_s=elapsed, time_to_goal_sim_s=goal_time)
    _write_json(result_path, result)
    trajectory = run / "episode_trajectory.csv"
    with trajectory.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.reader(stream))
    rows[-1][1] = str(terminal_sim)
    _write_csv(trajectory, rows[0], rows[1:])
    with pytest.raises(IngestionError, match=error):
        _ingest(tmp_path, config, [run])


def test_policy_localization_provenance_is_required_when_protocol_requires_it(
    tmp_path: Path,
):
    config = _configuration(tmp_path)
    protocol = yaml.safe_load(config["protocol"].read_text())
    protocol["localization"] = {"policy_requires_amcl_goal_assistance": True}
    config["protocol"].write_text(yaml.safe_dump(protocol), encoding="utf-8")
    run = _make_run(tmp_path, config)
    with pytest.raises(IngestionError, match="AMCL goal transform provenance"):
        _ingest(tmp_path, config, [run])


def test_source_identity_sidecar_must_match_result(tmp_path: Path):
    config = _configuration(tmp_path)
    run = _make_run(tmp_path, config)
    (run / "source_identity.json").unlink()
    with pytest.raises(IngestionError, match="source_identity.json"):
        _ingest(tmp_path, config, [run])


def test_held_out_ingestion_requires_immutable_benchmark_plan(tmp_path: Path):
    with pytest.raises(IngestionError, match="requires the immutable benchmark plan"):
        ingest_navigation_runs(
            [tmp_path / "not_read_before_plan_gate"],
            workspace_root=tmp_path,
            scenario_manifest=tmp_path / "missing_manifest.yaml",
            policy_manifest=tmp_path / "missing_policy.yaml",
            protocol=tmp_path / "missing_protocol.yaml",
            runtime_contract=tmp_path / "missing_contract.yaml",
            expected_split="held_out_test",
        )



def test_c2_ingestion_accepts_matching_twist_stamped_supervisor_and_bridge(tmp_path: Path):
    config = _configuration_with_c2_source_protocol(tmp_path)
    config["final_command_type"] = "geometry_msgs/msg/TwistStamped"
    run = _make_run(tmp_path, config, "twist-stamped-run")
    result = ingest_navigation_runs(
        [run],
        workspace_root=tmp_path,
        scenario_manifest=config["manifest"],
        policy_manifest=config["policy_manifest"],
        protocol=config["protocol"],
        runtime_contract=config["runtime_contract"],
        expected_split="validation",
    )
    assert result["episode_rows"][0]["outcome"] == "success"

def test_layout_asset_metadata_supplies_map_image_identity_to_scenario():
    from robot_aplus_rl.benchmark_result_ingestion import _scenario_with_layout_asset_metadata
    scenario={
        "scenario_id":"open-held_out_test-00-00","layout_id":"layout-a",
        "split":"held_out_test","category":"open","world_file":"worlds/a.sdf",
        "world_sha256":"a"*64,"map_yaml":"worlds/a.yaml","map_yaml_sha256":"b"*64,
    }
    layout={
        **scenario,"map_image":"worlds/a.pgm","map_image_sha256":"c"*64,
    }
    enriched=_scenario_with_layout_asset_metadata(scenario,{"layout-a":layout})
    assert enriched["map_image"]=="worlds/a.pgm"
    assert enriched["map_image_sha256"]=="c"*64


def test_layout_asset_metadata_rejects_scenario_layout_mismatch():
    from robot_aplus_rl.benchmark_result_ingestion import _scenario_with_layout_asset_metadata
    scenario={"scenario_id":"bad","layout_id":"layout-a","world_sha256":"a"*64}
    layout={"layout_id":"layout-a","world_sha256":"b"*64,"map_image":"a.pgm","map_image_sha256":"c"*64}
    with pytest.raises(IngestionError,match="scenario/layout world_sha256"):
        _scenario_with_layout_asset_metadata(scenario,{"layout-a":layout})


def test_combined_supervisor_trace_accepts_only_verified_downstream_pid(tmp_path: Path):
    config=_configuration(tmp_path)
    run=_make_run(tmp_path,config,"remote-status","success")
    result=ingest_navigation_runs(
        [run],workspace_root=config["root"],scenario_manifest=config["manifest"],
        policy_manifest=config["policy_manifest"],protocol=config["protocol"],
        runtime_contract=config["runtime_contract"],expected_split="validation",
    )
    assert result["episode_rows"][0]["outcome"]=="success"
    trace=run/"supervisor.jsonl"
    rows=[json.loads(line) for line in trace.read_text().splitlines()]
    rows[-1]["pid"]=999
    _write_jsonl(trace,rows)
    with pytest.raises(IngestionError,match="supervisor trace process provenance"):
        ingest_navigation_runs(
            [run],workspace_root=config["root"],scenario_manifest=config["manifest"],
            policy_manifest=config["policy_manifest"],protocol=config["protocol"],
            runtime_contract=config["runtime_contract"],expected_split="validation",
        )


def test_tf_source_timestamps_are_checked_per_frame_pair():
    rows = [
        {"parent_frame": "map", "child_frame": "odom", "stamp": "3.7"},
        {"parent_frame": "odom", "child_frame": "base_link", "stamp": "2.72"},
        {"parent_frame": "map", "child_frame": "odom", "stamp": "3.734"},
        {"parent_frame": "odom", "child_frame": "base_link", "stamp": "2.75"},
    ]
    _validate_grouped_timeline(
        rows, "stamp", "paired TF", ("parent_frame", "child_frame")
    )


def test_tf_source_timestamp_rewind_within_frame_pair_is_rejected():
    rows = [
        {"parent_frame": "odom", "child_frame": "base_link", "stamp": "2.75"},
        {"parent_frame": "map", "child_frame": "odom", "stamp": "3.734"},
        {"parent_frame": "odom", "child_frame": "base_link", "stamp": "2.72"},
    ]
    with pytest.raises(IngestionError, match="odom/base_link"):
        _validate_grouped_timeline(
            rows, "stamp", "paired TF", ("parent_frame", "child_frame")
        )


def test_initial_tf_without_clock_sample_is_allowed_before_first_clock_receipt():
    _validate_tf_clock_pairs(
        [
            {"receipt_wall": "1.0", "transform_sim_time_s": "0.42",
             "clock_sim_time_s": "", "clock_minus_transform_s": ""},
            {"receipt_wall": "1.1", "transform_sim_time_s": "0.44",
             "clock_sim_time_s": "0.441", "clock_minus_transform_s": "0.001"},
        ],
        [{"receipt_wall": "1.001", "simulation_time_s": "0.421"}],
    )


def test_tf_clock_sample_missing_after_clock_stream_starts_is_rejected():
    with pytest.raises(IngestionError, match="missing after the first /clock receipt"):
        _validate_tf_clock_pairs(
            [
                {"receipt_wall": "1.1", "transform_sim_time_s": "0.44",
                 "clock_sim_time_s": "0.441", "clock_minus_transform_s": "0.001"},
                {"receipt_wall": "1.2", "transform_sim_time_s": "0.45",
                 "clock_sim_time_s": "", "clock_minus_transform_s": ""},
            ],
            [{"receipt_wall": "1.0", "simulation_time_s": "0.421"}],
        )


def test_tf_clock_pair_delta_must_match_stored_timestamps():
    with pytest.raises(IngestionError, match="disagrees with its timestamps"):
        _validate_tf_clock_pairs(
            [{"receipt_wall": "1.1", "transform_sim_time_s": "0.44",
              "clock_sim_time_s": "0.441", "clock_minus_transform_s": "0.002"}],
            [{"receipt_wall": "1.0", "simulation_time_s": "0.421"}],
        )


def test_recorded_configuration_alias_resolves_to_same_frozen_file(tmp_path: Path):
    from robot_aplus_rl.benchmark_result_ingestion import _load_frozen_config
    config = _configuration(tmp_path)
    canonical = tmp_path / "ai/configs/navigation_benchmark"
    legacy = canonical.with_name("stage_c")
    legacy.symlink_to(canonical.name, target_is_directory=True)
    protocol = yaml.safe_load(config["protocol"].read_text())
    for key in ("scenario_manifest", "policy_manifest", "runtime_contract"):
        protocol["benchmark"][key] = protocol["benchmark"][key].replace(
            "navigation_benchmark", "stage_c"
        )
    config["protocol"].write_text(yaml.safe_dump(protocol), encoding="utf-8")
    _load_frozen_config(tmp_path, config["manifest"], config["policy_manifest"],
                        config["protocol"], config["runtime_contract"])


def test_configuration_alias_does_not_accept_different_file_with_identical_bytes(tmp_path: Path):
    from robot_aplus_rl.benchmark_result_ingestion import _load_frozen_config
    config = _configuration(tmp_path)
    duplicate = config["manifest"].with_name("duplicate_manifest.yaml")
    duplicate.write_bytes(config["manifest"].read_bytes())
    protocol = yaml.safe_load(config["protocol"].read_text())
    protocol["benchmark"]["scenario_manifest"] = duplicate.relative_to(tmp_path).as_posix()
    config["protocol"].write_text(yaml.safe_dump(protocol), encoding="utf-8")
    with pytest.raises(IngestionError, match="protocol points"):
        _load_frozen_config(tmp_path, config["manifest"], config["policy_manifest"],
                            config["protocol"], config["runtime_contract"])


def test_configuration_alias_rejects_target_outside_workspace(tmp_path: Path):
    from robot_aplus_rl.benchmark_result_ingestion import _configuration_reference_matches
    root = tmp_path / "workspace"
    root.mkdir()
    outside = tmp_path / "outside.yaml"
    outside.write_text("data: frozen", encoding="utf-8")
    (root / "escape.yaml").symlink_to(outside)
    assert not _configuration_reference_matches(root, "escape.yaml", outside)


@pytest.mark.parametrize("reference", ["../outside.yaml", "/outside.yaml", "", None])
def test_configuration_reference_rejects_nonrelative_or_missing_identity(tmp_path: Path, reference):
    from robot_aplus_rl.benchmark_result_ingestion import _configuration_reference_matches
    assert not _configuration_reference_matches(tmp_path, reference, tmp_path / "frozen.yaml")


def _prepare_synthetic_heldout_bundle(
    root: Path, monkeypatch: pytest.MonkeyPatch, *, include_unrun_sac_entry: bool = False
) -> tuple[dict[str, object], Path, Path, dict[str, object]]:
    """Build a one-entry frozen-plan fixture without starting ROS or Gazebo."""
    import robot_aplus_rl.navigation_benchmark_plan as plan_module

    config = _configuration(root)
    manifest = yaml.safe_load(Path(config["manifest"]).read_text(encoding="utf-8"))
    scenario = manifest["scenarios"][0]
    scenario["split"] = "held_out_test"
    manifest_path = Path(config["manifest"])
    manifest_path.write_text(yaml.safe_dump(manifest, sort_keys=False), encoding="utf-8")
    config["manifest_sha"] = hashlib.sha256(manifest_path.read_bytes()).hexdigest()

    protocol_path = Path(config["protocol"])
    protocol = yaml.safe_load(protocol_path.read_text(encoding="utf-8"))
    protocol["benchmark"]["scenario_manifest_sha256"] = config["manifest_sha"]
    protocol["benchmark"]["held_out_test_scenario_list_sha256"] = hashlib.sha256(
        json.dumps([scenario], sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()
    protocol_path.write_text(yaml.safe_dump(protocol, sort_keys=False), encoding="utf-8")

    run = _make_run(root, config)
    result_path = run / "result.json"
    result = json.loads(result_path.read_text(encoding="utf-8"))
    scenario_id = scenario["scenario_id"]
    entry = {
        "entry_id": "001-ppo-" + scenario_id,
        "scenario_id": scenario_id,
        "split": "held_out_test",
        "method": "ppo",
        "world_sha256": scenario["world_sha256"],
        "map_yaml_sha256": scenario.get("map_yaml_sha256"),
        "map_image_sha256": scenario.get("map_image_sha256"),
    }
    entries = [entry]
    if include_unrun_sac_entry:
        entries.append({
            **entry,
            "entry_id": "002-synthetic-sac-" + scenario_id,
            "method": "sac",
        })

    config_paths = {
        "scenario_manifest": Path(config["manifest"]).resolve(),
        "policy_manifest": Path(config["policy_manifest"]).resolve(),
        "protocol": protocol_path.resolve(),
        "runtime_contract": Path(config["runtime_contract"]).resolve(),
    }
    freeze_path = root / "ai" / "configs" / "navigation_benchmark" / "synthetic_freeze.json"
    _write_json(freeze_path, {"result": "PASS", "fixture_only": True})
    config_hashes = {
        name: hashlib.sha256(path.read_bytes()).hexdigest()
        for name, path in config_paths.items()
    }
    config_hashes["freeze_verification"] = hashlib.sha256(freeze_path.read_bytes()).hexdigest()
    source_identity = json.loads((run / "source_identity.json").read_text(encoding="utf-8"))
    monkeypatch.setattr(plan_module, "_source_identity", lambda _root: source_identity)

    plan: dict[str, object] = {
        "workspace_root": str(root.resolve()),
        "config_paths": {key: str(value) for key, value in config_paths.items()},
        "config_sha256": config_hashes,
        "freeze_verification": {"path": str(freeze_path.resolve())},
        "runtime_plugin": {
            "path": str(Path(config["library"]).resolve()),
            "sha256": config["library_sha"],
        },
        "checkpoints": {
            "ppo": {
                "path": str(Path(config["checkpoint"]).resolve()),
                "sha256": config["checkpoint_sha"],
            },
        },
        "source_identity": source_identity,
        "superseded_prelaunch_failures": [],
        "adopted_prior_results": [],
        "entries": entries,
        "schedule_sha256": plan_module.digest(entries),
    }
    plan["plan_sha256"] = plan_module.digest(plan)
    plan_path = root / "benchmark_plan.json"
    _write_json(plan_path, plan)

    result["benchmark_entry_id"] = entry["entry_id"]
    result["benchmark_plan_sha256"] = plan["plan_sha256"]
    _write_json(result_path, result)
    return config, run, plan_path, plan


def _ingest_heldout(
    root: Path, config: dict[str, object], run: Path, plan_path: Path
) -> dict[str, object]:
    return ingest_navigation_runs(
        [run],
        workspace_root=root,
        scenario_manifest=config["manifest"],
        policy_manifest=config["policy_manifest"],
        protocol=config["protocol"],
        runtime_contract=config["runtime_contract"],
        expected_split="held_out_test",
        benchmark_plan_path=plan_path,
        require_complete_coverage=True,
    )


def _record_heldout_attempt(root, config, run, plan_path, plan, *, status="PASS"):
    from robot_aplus_rl.navigation_benchmark_ledger import append_attempt_event

    validated = ingest_navigation_runs(
        [run], workspace_root=root, scenario_manifest=config["manifest"],
        policy_manifest=config["policy_manifest"], protocol=config["protocol"],
        runtime_contract=config["runtime_contract"], expected_split="held_out_test",
        benchmark_plan_path=plan_path,
    )
    receipt, = validated["receipts"]
    hashes = receipt["evidence_sha256"]
    ledger = plan_path.parent / "attempts.jsonl"
    plan_sha = plan["plan_sha256"]
    entry_id = receipt["benchmark_entry_id"]
    append_attempt_event(ledger, plan_sha, entry_id, "attempt_started")
    append_attempt_event(ledger, plan_sha, entry_id, "attempt_finished", {
        "result_status": status, "run_directory": str(run.resolve()),
        "result_json_sha256": hashes["result.json"], "evidence_sha256": hashes,
    })


def test_frozen_heldout_plan_ingestion_validates_complete_coverage_and_writes_outputs(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    config, run, plan_path, plan = _prepare_synthetic_heldout_bundle(tmp_path, monkeypatch)
    _record_heldout_attempt(tmp_path, config, run, plan_path, plan)

    result = _ingest_heldout(tmp_path, config, run, plan_path)

    assert result["complete_coverage"] is True
    assert result["benchmark_plan_sha256"] == plan["plan_sha256"]
    assert result["episode_rows"][0]["benchmark_entry_id"] == plan["entries"][0]["entry_id"]
    assert result["episode_rows"][0]["result_provenance"] == "current_plan_attempt"
    output = tmp_path / "heldout_metrics"
    write_ingestion_outputs(result, output, [run])
    aggregate = json.loads((output / "aggregate_metrics.json").read_text(encoding="utf-8"))
    receipt = json.loads((output / "validation_receipt.json").read_text(encoding="utf-8"))
    with (output / "episode_metrics.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert aggregate["complete_coverage"] is True
    assert aggregate["paired_success_comparisons"]["status"] == "not_run"
    assert aggregate["benchmark_plan_sha256"] == plan["plan_sha256"]
    assert aggregate["heldout_coverage"]["status"] == "all_entries_ingested"
    assert aggregate["heldout_coverage"]["by_method"]["ppo"] == {
        "scheduled": 1, "ingested": 1, "valid": 1, "infrastructure_failure": 0,
        "adopted_prior_attempt": 0, "without_ingested_evidence": 0,
    }
    assert rows[0]["benchmark_entry_id"] == plan["entries"][0]["entry_id"]
    assert rows[0]["result_provenance"] == "current_plan_attempt"
    assert receipt["runs"][0]["benchmark_entry_id"] == plan["entries"][0]["entry_id"]


@pytest.mark.parametrize("ledger_state", ["missing", "failed", "trace_changed"])
def test_complete_heldout_export_requires_the_accepted_evidence(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, ledger_state: str,
):
    config, run, plan_path, plan = _prepare_synthetic_heldout_bundle(tmp_path, monkeypatch)
    expected_error = "attempt ledger is incomplete or invalid"
    if ledger_state != "missing":
        _record_heldout_attempt(tmp_path, config, run, plan_path, plan,
                                status="FAIL" if ledger_state == "failed" else "PASS")
    if ledger_state == "trace_changed":
        trace = run / "watchdog.jsonl"
        # Whitespace preserves the parsed records, but changes the accepted bytes.
        trace.write_text(" " + trace.read_text(encoding="utf-8"), encoding="utf-8")
        expected_error = "evidence differs from the successful attempt ledger"
    with pytest.raises(IngestionError, match=expected_error):
        _ingest_heldout(tmp_path, config, run, plan_path)


def test_frozen_heldout_plan_ingestion_rejects_missing_scheduled_entry(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    config, run, plan_path, _plan = _prepare_synthetic_heldout_bundle(
        tmp_path, monkeypatch, include_unrun_sac_entry=True
    )

    with pytest.raises(IngestionError, match="coverage missing 1 entries"):
        _ingest_heldout(tmp_path, config, run, plan_path)


def test_heldout_coverage_counts_adopted_and_infrastructure_separately():
    plan = {"entries": [
        {"entry_id": entry_id, "method": "ppo"} for entry_id in ("prior", "infra", "missing")
    ]}
    rows = [
        {"benchmark_entry_id": "prior", "outcome": "safety_abort", "result_provenance": "adopted_prior_attempt"},
        {"benchmark_entry_id": "infra", "outcome": "infrastructure_failure",
         "result_provenance": "current_plan_attempt"},
    ]
    coverage = _heldout_coverage(plan, rows)

    assert coverage["status"] == "partial"
    assert coverage["entry_ids_without_ingested_evidence"] == ["missing"]
    assert coverage["by_method"]["ppo"] == {
        "scheduled": 3, "ingested": 2, "valid": 1, "infrastructure_failure": 1,
        "adopted_prior_attempt": 1, "without_ingested_evidence": 1,
    }


def test_partial_heldout_export_keeps_missing_method_and_no_comparison(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    config, run, plan_path, plan = _prepare_synthetic_heldout_bundle(
        tmp_path, monkeypatch, include_unrun_sac_entry=True,
    )
    result = ingest_navigation_runs(
        [run],
        workspace_root=tmp_path,
        scenario_manifest=config["manifest"],
        policy_manifest=config["policy_manifest"],
        protocol=config["protocol"],
        runtime_contract=config["runtime_contract"],
        expected_split="held_out_test",
        benchmark_plan_path=plan_path,
    )
    missing, = [entry["entry_id"] for entry in plan["entries"] if entry["method"] == "sac"]
    coverage = result["heldout_coverage"]
    assert coverage["entry_ids_without_ingested_evidence"] == [missing]
    assert coverage["by_method"]["sac"] == {
        "scheduled": 1, "ingested": 0, "valid": 0, "infrastructure_failure": 0,
        "adopted_prior_attempt": 0, "without_ingested_evidence": 1,
    }
    assert coverage["status"] == "partial"
    assert result["paired_success_comparisons"]["status"] == "not_run"


def test_frozen_heldout_plan_ingestion_rejects_bundle_from_different_plan(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    config, run, plan_path, plan = _prepare_synthetic_heldout_bundle(tmp_path, monkeypatch)
    result_path = run / "result.json"
    result = json.loads(result_path.read_text(encoding="utf-8"))
    result["benchmark_plan_sha256"] = "0" * 64
    _write_json(result_path, result)

    with pytest.raises(IngestionError, match="plan identity does not match"):
        _ingest_heldout(tmp_path, config, run, plan_path)



@pytest.mark.parametrize(
    ("protocol", "reference"),
    [
        ({"benchmark": {"nav2_params_candidate": "candidate.yaml"}}, "candidate.yaml"),
        ({"benchmark": {"nav2_params": "frozen.yaml", "nav2_params_candidate": "candidate.yaml"}},
         "frozen.yaml"),
        ({"nav2_params_candidate": "legacy.yaml"}, "legacy.yaml"),
        ({"benchmark": {"nav2_params": 42, "nav2_params_candidate": "candidate.yaml"}}, None),
    ],
)
def test_nav2_parameter_reference_matches_protocol_schema(protocol, reference):
    assert _nav2_parameter_reference(protocol) == reference


def test_current_plan_amcl_runtime_requires_the_frozen_loaded_binary(tmp_path, monkeypatch):
    from robot_aplus_rl import benchmark_result_ingestion as ingestion
    from robot_aplus_rl import nav2_runtime_dependencies

    library = tmp_path / "overlay/lib/libamcl_core.so"
    library.parent.mkdir(parents=True)
    library.write_bytes(b"pinned AMCL")
    library_sha = hashlib.sha256(library.read_bytes()).hexdigest()
    requirements = tmp_path / "ai/configs/navigation_benchmark/nav2_runtime_requirements.yaml"
    requirements.parent.mkdir(parents=True)
    requirements.write_text("amcl_overlay: {}\n")
    identity = {
        "source_repository": "https://example.invalid/navigation2.git",
        "source_tag": "1.3.14",
        "source_commit": "a" * 40,
        "patch_path": "/tmp/amcl.patch",
        "patch_sha256": "b" * 64,
        "manifest_path": "/tmp/manifest.json",
        "manifest_sha256": "c" * 64,
        "library_path": str(library),
        "library_sha256": library_sha,
        "library_bytes": library.stat().st_size,
    }
    monkeypatch.setattr(nav2_runtime_dependencies, "verify_amcl_overlay_manifest",
                        lambda _path: identity)
    plan = {
        "config_paths": {"lifecycle_requirements": str(requirements)},
        "amcl_runtime": identity,
    }
    result = {"nav2_runtime": {
        "amcl_overlay_identity": identity,
        "amcl_loaded_library": {
            "result": "PASS", "mapped_library": str(library), "sha256": library_sha,
            "verification": "live_process_group_proc_maps", "pid": 101,
            "process_group_id": 100,
        },
    }}
    ingestion._validate_current_plan_amcl_runtime(result, plan, tmp_path)

    result["nav2_runtime"]["amcl_loaded_library"]["sha256"] = "0" * 64
    with pytest.raises(IngestionError, match="did not prove the pinned AMCL binary"):
        ingestion._validate_current_plan_amcl_runtime(result, plan, tmp_path)
