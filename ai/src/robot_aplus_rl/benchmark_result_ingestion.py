"""Validate immutable Stage C episode evidence before metric aggregation.

This adapter implements the repository's user-authorized working protocol. It
does not establish official capstone acceptance criteria or infer success from
movement. Source evidence is read-only; generated CSV/JSON files go to a
separate, previously absent output directory.
"""

from __future__ import annotations

import csv
import hashlib
import json
import bisect
import math
import statistics
from collections.abc import Iterable
from itertools import combinations
from pathlib import Path
from typing import Any

import yaml

from robot_aplus_rl.gazebo_benchmark_metrics import (
    InsufficientPairedCoverage, aggregate_episodes, paired_cluster_bootstrap_success_difference,
)
from robot_aplus_rl.navigation_episode import (
    benchmark_timeout_wall_s_from_event, unexpected_robot_contact,
)
from robot_aplus_rl.navigation_benchmark_ledger import (
    LedgerError, read_attempt_ledger, require_complete_plan_ledger,
)
from robot_aplus_rl.navigation_benchmark_plan import (
    validate_policy_runtime_profile,
    BenchmarkPlanError, get_plan_entry, load_benchmark_plan, validate_complete_coverage,
    validate_plan_current,
)


class IngestionError(ValueError):
    """The input bundle is incomplete, stale, or inconsistent with the freeze."""


CORE_EPISODE_FILES = (
    "source_identity.json",
    "episode_trajectory.csv",
    "final_commands.csv",
    "gazebo_trajectory.csv",
    "odometry_samples.csv",
    "scan_samples.csv",
    "tf_samples.csv",
    "tf_pair_samples.csv",
    "clock_samples.csv",
    "readiness_timeline.csv",
    "watchdog_status.csv",
    "contact_events.csv",
    "watchdog.jsonl",
    "watchdog.jsonl.summary.json",
    "supervisor.jsonl",
    "supervisor.jsonl.summary.json",
    "supervisor_identity.json",
    "loaded_plugin_identity.json",
    "simulation.cleanup.json",
)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _read_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise IngestionError(f"cannot read JSON {path}: {exc}") from exc
    if not isinstance(value, dict):
        raise IngestionError(f"JSON root must be an object: {path}")
    return value


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError as exc:
        raise IngestionError(f"cannot read trace {path}: {exc}") from exc
    records: list[dict[str, Any]] = []
    for line_number, line in enumerate(lines, start=1):
        if not line.strip():
            continue
        try:
            value = json.loads(line)
        except json.JSONDecodeError as exc:
            raise IngestionError(f"invalid JSONL {path}:{line_number}: {exc}") from exc
        if not isinstance(value, dict):
            raise IngestionError(f"JSONL row must be an object: {path}:{line_number}")
        records.append(value)
    if not records:
        raise IngestionError(f"trace is empty: {path}")
    return records


def _read_csv(path: Path, required: tuple[str, ...], *, allow_header_only: bool = False
              ) -> list[dict[str, str]]:
    try:
        with path.open(encoding="utf-8", newline="") as stream:
            reader = csv.DictReader(stream)
            headers = tuple(reader.fieldnames or ())
            rows = list(reader)
    except OSError as exc:
        raise IngestionError(f"cannot read CSV {path}: {exc}") from exc
    missing = set(required) - set(headers)
    if missing:
        raise IngestionError(f"CSV {path} is missing columns: {sorted(missing)}")
    if not rows and not allow_header_only:
        raise IngestionError(f"CSV has no data rows: {path}")
    return rows


def _load_yaml(path: Path) -> dict[str, Any]:
    try:
        value = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise IngestionError(f"cannot read YAML {path}: {exc}") from exc
    if not isinstance(value, dict):
        raise IngestionError(f"YAML root must be a mapping: {path}")
    return value


def _finite(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise IngestionError(f"{label} must be a finite number")
    number = float(value)
    if not math.isfinite(number):
        raise IngestionError(f"{label} must be a finite number")
    return number


def _finite_csv(value: Any, label: str) -> float:
    """Parse a CSV scalar while rejecting blank, malformed, and non-finite data."""
    if not isinstance(value, str) or not value.strip():
        raise IngestionError(f"{label} must be a finite CSV number")
    try:
        number = float(value)
    except ValueError as exc:
        raise IngestionError(f"{label} must be a finite CSV number") from exc
    if not math.isfinite(number):
        raise IngestionError(f"{label} must be a finite CSV number")
    return number


def _resolve_recorded_path(value: str, workspace_root: Path) -> Path:
    path = Path(value)
    return path.resolve() if path.is_absolute() else (workspace_root / path).resolve()


def _validate_source_identity(run_dir: Path, result: dict[str, Any]) -> dict[str, Any]:
    identity = _read_json(run_dir / "source_identity.json")
    if result.get("source_identity") != identity:
        raise IngestionError("result.json and source_identity.json disagree")
    if (identity.get("clock") != "CLOCK_MONOTONIC"
            or identity.get("capture_phase") != "before_simulator_launch"
            or identity.get("boot_id") != result.get("boot_id")):
        raise IngestionError("source identity is missing a comparable pre-launch clock/boot identity")
    _finite(identity.get("captured_monotonic_ns"), "source identity capture timestamp")
    for key in ("working_tree_source_sha256", "dirty_patch_sha256",
                "source_status_sha256", "tracked_patch_sha256"):
        value = identity.get(key)
        if (not isinstance(value, str) or len(value) != 64
                or any(char not in "0123456789abcdef" for char in value)):
            raise IngestionError(f"source identity {key} is not a SHA-256 digest")
    files = identity.get("source_files")
    if not isinstance(files, list) or not files:
        raise IngestionError("source identity has no content-addressed file list")
    names: list[str] = []
    for row in files:
        if not isinstance(row, dict) or not isinstance(row.get("path"), str):
            raise IngestionError("source identity file entry is malformed")
        path = Path(row["path"])
        digest = row.get("sha256")
        if path.is_absolute() or ".." in path.parts or not isinstance(digest, str) or len(digest) != 64:
            raise IngestionError("source identity contains an unsafe path or malformed file hash")
        if any(char not in "0123456789abcdef" for char in digest):
            raise IngestionError("source identity contains a non-hex file hash")
        names.append(path.as_posix())
    if names != sorted(set(names)) or identity.get("source_file_count") != len(names):
        raise IngestionError("source identity file list is duplicated, unordered, or miscounted")
    return identity


def _scenario_with_layout_asset_metadata(
    scenario: dict[str, Any], layouts_by_id: dict[str, dict[str, Any]]
) -> dict[str, Any]:
    layout_id=scenario.get("layout_id")
    if not layouts_by_id:
        return dict(scenario)
    layout=layouts_by_id.get(layout_id)
    if not isinstance(layout,dict):
        raise IngestionError(f"scenario layout is missing from manifest: {layout_id!r}")
    for key in ("split","category","world_file","world_sha256","map_yaml","map_yaml_sha256"):
        if key in scenario and scenario.get(key)!=layout.get(key):
            raise IngestionError(f"scenario/layout {key} identity mismatch for {scenario.get('scenario_id')}")
    enriched=dict(scenario)
    for key in ("map_image","map_image_sha256"):
        value=layout.get(key)
        if not isinstance(value,str) or not value:
            raise IngestionError(f"layout {layout_id!r} lacks {key}")
        if key in scenario and scenario.get(key)!=value:
            raise IngestionError(f"scenario/layout {key} identity mismatch for {scenario.get('scenario_id')}")
        enriched[key]=value
    return enriched


def _configuration_reference_matches(workspace_root: Path, reference: object, expected: Path) -> bool:
    """Accept a relative alias only when it resolves to the exact frozen file.

    This preserves recorded configuration paths across functional renaming.
    Identical bytes at a different path do not establish file identity.
    """
    if not isinstance(reference, str) or not reference:
        return False
    relative = Path(reference)
    if relative.is_absolute() or ".." in relative.parts:
        return False
    root = workspace_root.resolve()
    try:
        actual = (root / relative).resolve(strict=True)
        target = expected.resolve(strict=True)
    except (OSError, RuntimeError):
        return False
    return (actual.is_relative_to(root) and target.is_relative_to(root)
            and actual.is_file() and actual == target)



def _validate_current_plan_amcl_runtime(
    result_document: dict[str, Any], plan: dict[str, Any], workspace_root: Path,
) -> None:
    """Bind current held-out PPO/SAC evidence to the actual patched AMCL mapping."""
    requirements_ref = plan.get("config_paths", {}).get("lifecycle_requirements")
    expected_identity = plan.get("amcl_runtime")
    if not isinstance(requirements_ref, str) or not isinstance(expected_identity, dict):
        raise IngestionError("frozen plan lacks its pinned AMCL runtime identity")
    requirements_path = Path(requirements_ref).resolve()
    if not requirements_path.is_relative_to(workspace_root.resolve()):
        raise IngestionError("frozen AMCL runtime requirements escape the workspace")
    try:
        from robot_aplus_rl.nav2_runtime_dependencies import verify_amcl_overlay_manifest
        current_identity = verify_amcl_overlay_manifest(requirements_path)
    except (OSError, ValueError) as exc:
        raise IngestionError(f"frozen AMCL runtime pin is invalid: {exc}") from exc
    if current_identity != expected_identity:
        raise IngestionError("AMCL source, patch, manifest, or library changed after plan freeze")
    nav2_runtime = result_document.get("nav2_runtime")
    if not isinstance(nav2_runtime, dict):
        raise IngestionError("current policy episode lacks AMCL runtime provenance")
    if nav2_runtime.get("amcl_overlay_identity") != expected_identity:
        raise IngestionError("episode AMCL overlay identity differs from the frozen plan")
    loaded = nav2_runtime.get("amcl_loaded_library")
    if (not isinstance(loaded, dict) or loaded.get("result") != "PASS"
            or loaded.get("mapped_library") != expected_identity.get("library_path")
            or loaded.get("sha256") != expected_identity.get("library_sha256")
            or loaded.get("verification") != "live_process_group_proc_maps"
            or type(loaded.get("pid")) is not int or loaded["pid"] <= 0
            or type(loaded.get("process_group_id")) is not int
            or loaded["process_group_id"] <= 0):
        raise IngestionError("episode did not prove the pinned AMCL binary was loaded by its launch group")
    mapped_path = Path(loaded["mapped_library"])
    if not mapped_path.is_file() or sha256_file(mapped_path) != expected_identity["library_sha256"]:
        raise IngestionError("loaded AMCL binary no longer matches the frozen library hash")


def _manifest_protocol_reference_matches(
    workspace_root: Path,
    manifest_reference: object,
    protocol_file: Path,
    protocol: dict[str, Any],
) -> bool:
    if _configuration_reference_matches(workspace_root, manifest_reference, protocol_file):
        return True

    benchmark = protocol.get("benchmark")
    if not isinstance(benchmark, dict):
        return False
    source_reference = benchmark.get("scenario_manifest_source_protocol")
    source_sha256 = benchmark.get("scenario_manifest_source_protocol_sha256")
    if (not isinstance(source_sha256, str) or len(source_sha256) != 64
            or any(character not in "0123456789abcdef" for character in source_sha256)):
        return False

    root = workspace_root.resolve()
    if not isinstance(source_reference, str) or not source_reference:
        return False
    source_path = root / source_reference
    return (
        _configuration_reference_matches(workspace_root, manifest_reference, source_path)
        and source_path.is_file()
        and sha256_file(source_path) == source_sha256
    )

def _load_frozen_config(
    workspace_root: Path,
    scenario_manifest_path: Path,
    policy_manifest_path: Path,
    protocol_path: Path,
    runtime_contract_path: Path,
) -> dict[str, Any]:
    manifest_path = scenario_manifest_path.resolve()
    protocol_file = protocol_path.resolve()
    policy_file = policy_manifest_path.resolve()
    contract_file = runtime_contract_path.resolve()
    for path in (manifest_path, protocol_file, policy_file, contract_file):
        if not path.is_file():
            raise IngestionError(f"required frozen configuration is missing: {path}")

    manifest = _load_yaml(manifest_path)
    protocol = _load_yaml(protocol_file)
    policy_manifest = _load_yaml(policy_file)
    contract = _load_yaml(contract_file)
    manifest_sha = sha256_file(manifest_path)
    contract_rate = _finite(contract.get("sensors", {}).get("rate_sim_hz"),
                            "runtime LiDAR rate_sim_hz")
    policy_rate = _finite(policy_manifest.get("timing", {}).get("lidar_rate_sim_hz"),
                          "policy LiDAR rate_sim_hz")
    protocol_timing = protocol.get("simulation_sensor_timing", {})
    protocol_rate = _finite(protocol_timing.get("qualification_lidar_update_rate_hz"),
                            "protocol qualification LiDAR rate")
    if not (contract_rate == policy_rate == protocol_rate):
        raise IngestionError(
            f"LiDAR rate mismatch across runtime, policy, and protocol: "
            f"{contract_rate}, {policy_rate}, {protocol_rate}"
        )
    expected_rays = contract.get("sensors", {}).get("laser_samples")
    if isinstance(expected_rays, bool) or not isinstance(expected_rays, int) or expected_rays <= 0:
        raise IngestionError("runtime contract laser_samples is invalid")
    max_sensor_age = _finite(protocol_timing.get("maximum_sensor_age_wall_s"),
                              "maximum sensor age wall limit")
    if max_sensor_age <= 0.0:
        raise IngestionError("maximum sensor age wall limit must be positive")
    frozen_config_hashes = {
        "scenario_manifest": manifest_sha,
        "policy_manifest": sha256_file(policy_file),
        "protocol": sha256_file(protocol_file),
        "runtime_contract": sha256_file(contract_file),
    }

    benchmark = protocol.get("benchmark")
    if not isinstance(benchmark, dict):
        raise IngestionError("protocol is missing benchmark configuration")
    manifest_ref = benchmark.get("scenario_manifest")
    expected_manifest_ref = manifest_path.relative_to(workspace_root).as_posix()
    if not _configuration_reference_matches(workspace_root, manifest_ref, manifest_path):
        raise IngestionError(
            f"protocol points to {manifest_ref!r}, not {expected_manifest_ref!r}"
        )
    if not _configuration_reference_matches(workspace_root, benchmark.get("policy_manifest"), policy_file):
        raise IngestionError("protocol does not reference the supplied policy manifest")
    if not _configuration_reference_matches(workspace_root, benchmark.get("runtime_contract"), contract_file):
        raise IngestionError("protocol does not reference the supplied runtime contract")
    if not _manifest_protocol_reference_matches(
        workspace_root, manifest.get("protocol"), protocol_file, protocol
    ):
        raise IngestionError(
            "scenario manifest does not reference the supplied protocol or its pinned source protocol"
        )
    if not _configuration_reference_matches(workspace_root, manifest.get("runtime_contract"), contract_file):
        raise IngestionError("scenario manifest does not reference the supplied runtime contract")
    if benchmark.get("scenario_manifest_sha256") != manifest_sha:
        raise IngestionError("scenario manifest SHA-256 does not match protocol freeze")

    policy_caps = policy_manifest.get("action_contract", {})
    contract_caps = contract.get("action", {}).get("currently_qualified_policy_caps", {})
    protocol_caps = benchmark.get("common_evaluation_caps", {})
    cap_sets = (
        {
            "linear_mps": policy_caps.get("deployment_linear_max_mps"),
            "angular_radps": policy_caps.get("deployment_angular_max_radps"),
        },
        contract_caps,
        protocol_caps,
    )
    if any(not isinstance(caps, dict) for caps in cap_sets):
        raise IngestionError("policy, runtime, and protocol action caps must be mappings")
    normalized_caps = []
    required_cap_keys = {"linear_mps", "angular_radps"}
    for caps in cap_sets:
        if not required_cap_keys.issubset(caps):
            raise IngestionError("each action-cap contract must define linear and angular limits")
        normalized_caps.append({
            key: _finite(caps[key], f"action cap {key}") for key in required_cap_keys
        })
    if not (normalized_caps[0] == normalized_caps[1] == normalized_caps[2]):
        raise IngestionError(
            "action-cap mismatch across policy_manifest, runtime_contract, and protocol: "
            f"{normalized_caps}"
        )

    scenarios = manifest.get("scenarios")
    if not isinstance(scenarios, list) or not scenarios:
        raise IngestionError("frozen scenario manifest has no scenarios")
    layout_rows=manifest.get("layouts",[])
    if not isinstance(layout_rows,list):
        raise IngestionError("scenario manifest layouts must be a list")
    layouts_by_id={}
    for index,layout in enumerate(layout_rows):
        if not isinstance(layout,dict) or not isinstance(layout.get("layout_id"),str):
            raise IngestionError(f"layout {index} is malformed")
        layout_id=layout["layout_id"]
        if layout_id in layouts_by_id:
            raise IngestionError(f"duplicate layout_id in manifest: {layout_id}")
        layouts_by_id[layout_id]=layout
    scenario_by_id: dict[str, dict[str, Any]] = {}
    for index, scenario in enumerate(scenarios):
        if not isinstance(scenario, dict):
            raise IngestionError(f"scenario {index} must be a mapping")
        scenario_id = scenario.get("scenario_id")
        if not isinstance(scenario_id, str) or not scenario_id:
            raise IngestionError(f"scenario {index} has no scenario_id")
        if scenario_id in scenario_by_id:
            raise IngestionError(f"duplicate scenario_id in manifest: {scenario_id}")
        scenario_by_id[scenario_id] = _scenario_with_layout_asset_metadata(
            scenario,layouts_by_id)

    expected_heldout_hash = benchmark.get("held_out_test_scenario_list_sha256")
    heldout_rows = [row for row in scenarios if row.get("split") == "held_out_test"]
    if expected_heldout_hash is not None:
        canonical_heldout = json.dumps(
            heldout_rows, sort_keys=True, separators=(",", ":")
        ).encode("utf-8")
        actual_heldout_hash = hashlib.sha256(canonical_heldout).hexdigest()
        if expected_heldout_hash != actual_heldout_hash:
            raise IngestionError("held-out scenario list hash does not match canonical manifest rows")

    checkpoints = policy_manifest.get("checkpoints")
    if not isinstance(checkpoints, list):
        raise IngestionError("policy manifest has no checkpoint list")
    checkpoints_by_algorithm: dict[str, dict[str, Any]] = {}
    for checkpoint in checkpoints:
        if not isinstance(checkpoint, dict):
            raise IngestionError("checkpoint entry must be a mapping")
        algorithm = str(checkpoint.get("algorithm", "")).lower()
        if algorithm not in {"ppo", "sac"} or algorithm in checkpoints_by_algorithm:
            raise IngestionError(f"invalid or duplicate checkpoint algorithm: {algorithm!r}")
        checkpoints_by_algorithm[algorithm] = checkpoint

    return {
        "workspace_root": workspace_root.resolve(),
        "manifest_path": manifest_path,
        "manifest_sha256": manifest_sha,
        "manifest": manifest,
        "scenario_by_id": scenario_by_id,
        "policy_manifest": policy_manifest,
        "checkpoints_by_algorithm": checkpoints_by_algorithm,
        "protocol": protocol,
        "runtime_contract": contract,
        "common_caps": normalized_caps[0],
        "protocol_path": protocol_file,
        "policy_manifest_path": policy_file,
        "runtime_contract_path": contract_file,
        "frozen_config_sha256": frozen_config_hashes,
        "sensor_rate_hz": contract_rate,
        "sensor_ray_count": expected_rays,
        "maximum_sensor_age_wall_s": max_sensor_age,
        "policy_localization_required": bool(
            protocol.get("localization", {}).get("policy_requires_amcl_goal_assistance", False)
        ),
        "localization_position_error_limit_m": _finite(
            protocol.get("localization", {}).get("maximum_map_odom_position_error_m", 0.05),
            "maximum map-odom position error"
        ),
        "localization_yaw_error_limit_rad": _finite(
            protocol.get("localization", {}).get("maximum_map_odom_yaw_error_rad", 0.1),
            "maximum map-odom yaw error"
        ),
        "scan_rate_relative_tolerance": _finite(
            protocol_timing.get("qualification_rate_relative_tolerance", 0.1),
            "LiDAR rate relative tolerance"
        ),
    }


def _require_files(run_dir: Path, filenames: tuple[str, ...]) -> dict[str, str]:
    hashes: dict[str, str] = {}
    for filename in filenames:
        path = run_dir / filename
        if not path.is_file() or path.stat().st_size == 0:
            raise IngestionError(f"required evidence is missing or empty: {path}")
        hashes[filename] = sha256_file(path)
    return hashes


def _validate_timeline(rows: list[dict[str, str]], field: str, label: str) -> None:
    values = [_finite_csv(row[field], f"{label}.{field}") for row in rows]
    if any(right < left for left, right in zip(values, values[1:])):
        raise IngestionError(f"{label}.{field} rewinds")


def _validate_grouped_timeline(
    rows: list[dict[str, str]],
    field: str,
    label: str,
    group_fields: tuple[str, ...],
) -> None:
    """Validate source timestamps within each independently published stream."""
    previous_by_group: dict[tuple[str, ...], float] = {}
    for row in rows:
        group = tuple(row[key] for key in group_fields)
        value = _finite_csv(row[field], f"{label}.{field}")
        previous = previous_by_group.get(group)
        if previous is not None and value < previous:
            group_label = "/".join(group)
            raise IngestionError(
                f"{label}.{field} rewinds within transform stream {group_label}"
            )
        previous_by_group[group] = value


def _validate_tf_clock_pairs(
    rows: list[dict[str, str]], clock_rows: list[dict[str, str]]
) -> None:
    """Validate TF-to-clock observations, allowing only pre-clock unmatched TF rows.

    The observer records the latest received /clock value alongside each TF
    message. A TF callback can arrive just before the first clock callback; in
    that case both paired clock fields are intentionally blank. Missing pairs
    after the clock stream has begun remain an evidence error.
    """
    if not clock_rows:
        raise IngestionError("clock trace is empty while validating paired TF samples")
    first_clock_receipt = _finite_csv(
        clock_rows[0]["receipt_wall"], "clock.receipt_wall"
    )
    previous_clock_time: float | None = None
    matched_pairs = 0
    clock_stream_seen = False
    for row in rows:
        receipt = _finite_csv(row["receipt_wall"], "paired TF.receipt_wall")
        paired_clock = row["clock_sim_time_s"].strip()
        clock_delta = row["clock_minus_transform_s"].strip()
        if not paired_clock:
            if clock_delta:
                raise IngestionError(
                    "paired TF clock and clock-minus-transform fields must both be present"
                )
            if clock_stream_seen or receipt >= first_clock_receipt:
                raise IngestionError(
                    "paired TF clock sample is missing after the first /clock receipt"
                )
            continue
        clock_stream_seen = True
        clock_time = _finite_csv(paired_clock, "paired TF.clock_sim_time_s")
        transform_time = _finite_csv(
            row["transform_sim_time_s"], "paired TF.transform_sim_time_s"
        )
        delta = _finite_csv(clock_delta, "paired TF.clock_minus_transform_s")
        if abs((clock_time - transform_time) - delta) > 1e-6:
            raise IngestionError(
                "paired TF clock-minus-transform value disagrees with its timestamps"
            )
        if previous_clock_time is not None and clock_time < previous_clock_time:
            raise IngestionError("paired TF.clock_sim_time_s rewinds")
        previous_clock_time = clock_time
        matched_pairs += 1
    if matched_pairs == 0:
        raise IngestionError("paired TF trace has no TF-to-clock observations")


def _validate_policy_evidence(
    run_dir: Path,
    result_boot: str,
    policy: dict[str, Any],
    common_caps: dict[str, float],
) -> list[dict[str, Any]]:
    """Validate worker provenance and candidate evidence without payload matching."""
    worker = policy.get("worker_identity")
    if not isinstance(worker, dict):
        raise IngestionError("policy worker identity is missing")
    worker_pid = worker.get("pid")
    trace = _read_jsonl(run_dir / "worker.jsonl")
    if any(row.get("boot_id") != result_boot or row.get("pid") != worker_pid for row in trace):
        raise IngestionError("worker trace contains stale boot or process identity")
    trace_times = [_finite(row.get("monotonic_ns"), "worker monotonic_ns") for row in trace]
    # The asynchronous trace queues records after taking the timestamp.
    # A different producer can enqueue first while this thread is descheduled.
    # Legacy traces without thread identity retain the global ordering check.
    has_thread_ids = all(type(row.get("tid")) is int and row["tid"] > 0 for row in trace)
    last_timestamp_by_thread = {}
    for row, timestamp in zip(trace, trace_times, strict=True):
        key = row["tid"] if has_thread_ids else worker_pid
        if has_thread_ids and row.get("clock") != "CLOCK_MONOTONIC":
            raise IngestionError("worker trace contains a different clock domain")
        if timestamp < last_timestamp_by_thread.get(key, 0):
            raise IngestionError("worker trace monotonic_ns rewinds")
        last_timestamp_by_thread[key] = timestamp

    summary = _read_json(run_dir / "worker.jsonl.summary.json")
    if (summary.get("pid") != worker_pid or summary.get("boot_id") != result_boot
            or summary.get("written") != len(trace) or summary.get("dropped") != 0
            or summary.get("completed") is not True or summary.get("error") is not None):
        raise IngestionError("worker trace summary is incomplete or mismatched")

    candidate_events = [row for row in trace if row.get("event") == "policy_candidate"]
    candidates = _read_csv(
        run_dir / "policy_candidates.csv",
        ("created_monotonic_s", "linear_x", "angular_z", "created_monotonic_ns"),
        allow_header_only=True,
    )
    if len(candidate_events) != len(candidates):
        raise IngestionError("worker candidate trace and candidate CSV counts disagree")
    _validate_timeline(candidates, "created_monotonic_s", "policy candidate CSV")
    _validate_timeline(candidates, "created_monotonic_ns", "policy candidate CSV")
    for row in candidates:
        linear = _finite_csv(row["linear_x"], "policy candidate linear_x")
        angular = _finite_csv(row["angular_z"], "policy candidate angular_z")
        if abs(linear) > common_caps["linear_mps"] + 1e-9:
            raise IngestionError("policy candidate exceeds the frozen linear limit")
        if abs(angular) > common_caps["angular_radps"] + 1e-9:
            raise IngestionError("policy candidate exceeds the frozen angular limit")
        created_s = _finite_csv(row["created_monotonic_s"], "candidate created_monotonic_s")
        created_ns = _finite_csv(row["created_monotonic_ns"], "candidate created_monotonic_ns")
        if abs(created_s - created_ns / 1e9) > 1e-6:
            raise IngestionError("policy candidate monotonic timestamp columns disagree")
    return trace


def _supervisor_action_metrics(
    worker_trace: list[dict[str, Any]],
    supervisor_trace: list[dict[str, Any]],
    *,
    boot_id: str,
    worker_pid: int,
    supervisor_pid: int,
    expected_epoch: int,
) -> tuple[int | None, int | None]:
    """Count candidate-bearing ticks whose final ROS publish differs from policy output.

    The comparison is limited to the post-adapter worker candidate and the
    supervisor-owned ROS publish call. It does not measure worker-side clipping
    or Gazebo-side command acceptance.
    """
    relevant_worker = [
        row for row in worker_trace
        if row.get("event") in {"policy_feedback_decision", "policy_candidate"}
    ]
    relevant_supervisor = [
        (index, row) for index, row in enumerate(supervisor_trace)
        if row.get("event") in {
            "timer_start", "timer_end", "supervisor_decision",
            "cmd_vel_publish_call", "cmd_vel_publish_return", "scheduled_stop_drain",
        }
    ]
    if not relevant_worker or not relevant_supervisor:
        return None, None
    if any(
        row.get("clock") != "CLOCK_MONOTONIC" or row.get("boot_id") != boot_id
        or row.get("pid") != worker_pid for row in relevant_worker
    ):
        return None, None
    if any(
        row.get("clock") != "CLOCK_MONOTONIC" or row.get("boot_id") != boot_id
        or row.get("pid") != supervisor_pid for _, row in relevant_supervisor
    ):
        return None, None

    feedback_by_tick: dict[int, dict[str, Any]] = {}
    candidate_by_tick: dict[int, dict[str, Any]] = {}
    for row in relevant_worker:
        event = row.get("event")
        tick = row.get("tick_started_monotonic_ns")
        if isinstance(tick, bool) or not isinstance(tick, int) or tick < 0:
            return None, None
        target = feedback_by_tick if event == "policy_feedback_decision" else candidate_by_tick
        if tick in target:
            return None, None
        target[tick] = row
    if not candidate_by_tick:
        return None, None

    starts: dict[int, int] = {}
    decisions: dict[int, tuple[int, dict[str, Any]]] = {}
    ends: dict[int, int] = {}
    for index, row in relevant_supervisor:
        event = row.get("event")
        if event not in {"timer_start", "supervisor_decision", "timer_end"}:
            continue
        sequence = row.get("sequence")
        if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 1:
            return None, None
        target = starts if event == "timer_start" else ends if event == "timer_end" else decisions
        if sequence in target:
            return None, None
        target[sequence] = index if event != "supervisor_decision" else (index, row)

    if not decisions:
        return None, None
    candidate_ticks = 0
    modified_ticks = 0
    for sequence, (decision_index, decision) in decisions.items():
        created_at = decision.get("candidate_created_at")
        if created_at is None:
            continue
        if sequence not in starts or sequence not in ends:
            return None, None
        start_index = starts[sequence]
        end_index = ends[sequence]
        if not start_index < decision_index < end_index:
            return None, None
        if isinstance(created_at, bool) or not isinstance(created_at, (int, float)):
            return None, None
        if not math.isfinite(float(created_at)) or created_at < 0:
            return None, None
        candidate_tick = int(round(float(created_at) * 1_000_000_000))
        candidate = candidate_by_tick.get(candidate_tick)
        worker_feedback = feedback_by_tick.get(candidate_tick)
        if candidate is None or worker_feedback is None:
            return None, None
        worker_epoch = worker_feedback.get("clock_epoch")
        decision_epoch = decision.get("epoch")
        if (isinstance(worker_epoch, bool) or not isinstance(worker_epoch, int)
                or isinstance(decision_epoch, bool) or not isinstance(decision_epoch, int)
                or worker_epoch != expected_epoch or decision_epoch != expected_epoch):
            raise IngestionError("supervisor candidate trace crosses the recorded clock epoch")
        if (candidate.get("candidate_created_at") is None
                or int(round(_finite(candidate.get("candidate_created_at"),
                                     "worker candidate timestamp") * 1_000_000_000))
                != candidate_tick):
            return None, None

        interval_calls = [
            (index, row) for index, row in relevant_supervisor
            if row.get("event") == "cmd_vel_publish_call"
            and start_index < index < decision_index
        ]
        if (len(interval_calls) != 1
                or interval_calls[0][1].get("timer_sequence") not in (None, sequence)):
            return None, None
        call_index, call = interval_calls[0]
        publish_sequence = call.get("sequence")
        if isinstance(publish_sequence, bool) or not isinstance(publish_sequence, int):
            return None, None
        sequence_calls = [
            (index, row) for index, row in relevant_supervisor
            if row.get("event") == "cmd_vel_publish_call"
            and row.get("sequence") == publish_sequence
        ]
        if len(sequence_calls) != 1 or sequence_calls[0][0] != call_index:
            return None, None
        returns = [
            (index, row) for index, row in relevant_supervisor
            if row.get("event") == "cmd_vel_publish_return"
            and row.get("sequence") == publish_sequence
        ]
        if len(returns) != 1 or returns[0][1].get("timer_sequence") not in (None, sequence):
            return None, None
        return_index, returned = returns[0]
        if not call_index < return_index < decision_index:
            return None, None
        for field in ("linear_x", "angular_z"):
            if _finite(call.get(field), f"publish call {field}") != _finite(
                returned.get(field), f"publish return {field}"
            ):
                raise IngestionError("supervisor publish call and return payloads disagree")
        candidate_linear = _finite(candidate.get("linear_x"), "worker candidate linear_x")
        candidate_angular = _finite(candidate.get("angular_z"), "worker candidate angular_z")
        published_linear = _finite(call.get("linear_x"), "supervisor publish linear_x")
        published_angular = _finite(call.get("angular_z"), "supervisor publish angular_z")
        candidate_ticks += 1
        if (abs(candidate_linear - published_linear) > 1e-9
                or abs(candidate_angular - published_angular) > 1e-9):
            modified_ticks += 1

    if candidate_ticks == 0:
        return None, None
    return candidate_ticks, modified_ticks


def _nav2_parameter_reference(protocol: dict[str, Any]) -> str | None:
    """Read the frozen Nav2 or localization-only parameter reference."""
    benchmark = protocol.get("benchmark", {})
    reference = benchmark.get("nav2_params")
    if reference is None:
        reference = benchmark.get("nav2_params_candidate")
    if reference is None:
        reference = protocol.get("nav2_params_candidate")
    if reference is None:
        reference = benchmark.get("localization_params")
    if reference is None:
        reference = protocol.get("localization_params")
    return reference if isinstance(reference, str) else None


def _validate_run(
    run_dir: Path,
    config: dict[str, Any],
    expected_split: str,
) -> tuple[dict[str, Any], dict[str, Any]]:
    run_dir = run_dir.resolve()
    if not run_dir.is_dir():
        raise IngestionError(f"run directory does not exist: {run_dir}")
    result_path = run_dir / "result.json"
    if not result_path.is_file():
        raise IngestionError(f"missing result.json: {run_dir}")
    result = _read_json(result_path)
    source_identity = _validate_source_identity(run_dir, result)
    scenario_id = result.get("scenario_id")
    if not isinstance(scenario_id, str) or scenario_id not in config["scenario_by_id"]:
        raise IngestionError(f"scenario is not in the frozen manifest: {scenario_id!r}")
    scenario = config["scenario_by_id"][scenario_id]
    if scenario.get("split") != expected_split:
        raise IngestionError(
            f"scenario {scenario_id} is in split {scenario.get('split')!r}, "
            f"expected {expected_split!r}"
        )
    if result.get("manifest_sha256") != config["manifest_sha256"]:
        raise IngestionError(f"scenario manifest hash mismatch in {run_dir}")
    if result.get("world_sha256") != scenario.get("world_sha256"):
        raise IngestionError(f"world hash mismatch for scenario {scenario_id}")

    world_relative = scenario.get("world_file")
    if not isinstance(world_relative, str) or not world_relative:
        raise IngestionError(f"scenario {scenario_id} has no world_file")
    package_root = (config["workspace_root"] / "src" / "robot_aplus_simulation").resolve()
    world_root = (package_root / "worlds").resolve()
    world_path = (package_root / world_relative).resolve()
    if not world_path.is_relative_to(world_root):
        raise IngestionError(f"scenario world escapes the package worlds directory: {world_path}")
    if not world_path.is_file() or sha256_file(world_path) != scenario.get("world_sha256"):
        raise IngestionError(f"world file missing or stale for scenario {scenario_id}: {world_path}")

    method = result.get("navigation_method")
    if not isinstance(method, str) or method.strip().lower() not in {"ppo", "sac", "nav2"}:
        raise IngestionError("navigation_method must be PPO, SAC, or Nav2")
    policy_name = method.strip().lower()
    attempt_classification = result.get("attempt_classification")
    episode = result.get("episode")
    is_infrastructure_failure = (
        attempt_classification == "infrastructure_failure"
        or (isinstance(episode, dict) and episode.get("outcome") == "infrastructure_failure")
    )
    checkpoint_sha: str | None = None
    config_sha: str | None = None
    policy = result.get("policy")
    nav2_runtime = result.get("nav2_runtime")
    if policy_name in {"ppo", "sac"}:
        if not isinstance(policy, dict) or str(policy.get("algorithm", "")).lower() != policy_name:
            raise IngestionError(f"{policy_name} result is missing matching policy metadata")
        frozen = config["checkpoints_by_algorithm"].get(policy_name)
        if frozen is None:
            raise IngestionError(f"frozen checkpoint is missing for {policy_name}")
        checkpoint_sha = frozen.get("sha256")
        recorded_sha = policy.get("checkpoint_sha256")
        if not isinstance(checkpoint_sha, str) or recorded_sha != checkpoint_sha:
            raise IngestionError(f"{policy_name} checkpoint SHA-256 does not match the freeze")
        checkpoint_path = _resolve_recorded_path(str(frozen.get("path", "")),
                                                 config["workspace_root"])
        recorded_path = _resolve_recorded_path(str(policy.get("checkpoint", "")),
                                               config["workspace_root"])
        if not checkpoint_path.is_file() or recorded_path != checkpoint_path:
            raise IngestionError(f"{policy_name} checkpoint path does not match the frozen artifact")
        if sha256_file(checkpoint_path) != checkpoint_sha:
            raise IngestionError(f"frozen {policy_name} checkpoint file SHA-256 mismatch")
        run_caps = policy.get("qualification_caps")
        if not isinstance(run_caps, dict) or any(
            _finite(run_caps.get(key), f"{policy_name} run cap {key}") != expected
            for key, expected in config["common_caps"].items()
        ):
            raise IngestionError(f"{policy_name} run caps do not match the frozen common caps")
        worker = result.get("policy", {}).get("worker_identity")
        if not is_infrastructure_failure and (
            not isinstance(worker, dict) or worker.get("boot") != result.get("boot_id")
            or not isinstance(worker.get("pid"), int) or worker.get("pid") <= 0
        ):
            raise IngestionError(f"{policy_name} worker identity is stale or incomplete")
        method_files = (
            ("worker.jsonl", "worker.jsonl.summary.json", "policy_candidates.csv")
            if not is_infrastructure_failure else ()
        )
        if config["policy_localization_required"] and not is_infrastructure_failure:
            if result.get("amcl_goal_assistance_enabled") is not True or not isinstance(nav2_runtime, dict):
                raise IngestionError("policy episode lacks the required AMCL goal transform provenance")
            params_ref = _nav2_parameter_reference(config["protocol"])
            if params_ref is None:
                raise IngestionError("protocol has no frozen AMCL parameter path")
            params_path = _resolve_recorded_path(params_ref, config["workspace_root"])
            params_sha = sha256_file(params_path) if params_path.is_file() else None
            if (params_sha is None or nav2_runtime.get("params_sha256") != params_sha
                    or nav2_runtime.get("params_file") is None
                    or _resolve_recorded_path(str(nav2_runtime["params_file"]),
                                              config["workspace_root"]) != params_path
                    or nav2_runtime.get("localization_only") is not True):
                raise IngestionError("policy AMCL parameters or localization-only mode differ from the freeze")
            if (nav2_runtime.get("map_image_sha256") != scenario.get("map_image_sha256")
                    or nav2_runtime.get("map_yaml_sha256") != scenario.get("map_yaml_sha256")
                    or nav2_runtime.get("map_to_odom_observed_after_initial_pose") is not True):
                raise IngestionError("policy localization map or initial-pose TF provenance is stale")
            position_error = _finite(nav2_runtime.get("map_to_odom_position_error_m"),
                                      "map-odom position error")
            yaw_error = _finite(nav2_runtime.get("map_to_odom_yaw_error_rad"),
                                "map-odom yaw error")
            if (position_error > config["localization_position_error_limit_m"]
                    or yaw_error > config["localization_yaw_error_limit_rad"]):
                raise IngestionError("policy AMCL initial pose error exceeds the frozen tolerance")
    else:
        if not isinstance(nav2_runtime, dict):
            raise IngestionError("Nav2 result is missing nav2_runtime provenance")
        nav2_params_ref = _nav2_parameter_reference(config["protocol"])
        if nav2_params_ref is None:
            raise IngestionError("protocol has no frozen Nav2 parameter path")
        nav2_params_path = _resolve_recorded_path(nav2_params_ref, config["workspace_root"])
        config_sha = sha256_file(nav2_params_path) if nav2_params_path.is_file() else None
        if (config_sha is None or nav2_runtime.get("params_sha256") != config_sha
                or nav2_runtime.get("params_file") is None
                or _resolve_recorded_path(str(nav2_runtime["params_file"]),
                                          config["workspace_root"]) != nav2_params_path):
            raise IngestionError("Nav2 parameter file does not match the frozen configuration")
        method_files = ("nav2_action_status.jsonl", "nav2_commands.csv")

    if is_infrastructure_failure:
        if not isinstance(result.get("failure_event"), dict):
            raise IngestionError("infrastructure failure must include a structured failure_event")
        failure = result["failure_event"]
        if (failure.get("boot_id") != result.get("boot_id")
                or not isinstance(failure.get("event_id"), str)
                or not isinstance(failure.get("reason"), str)
                or not failure["reason"].strip()):
            raise IngestionError("infrastructure failure event lacks matching identity or reason")
        if result.get("result") != "FAIL":
            raise IngestionError("infrastructure_failure must retain a FAIL runner status")
        infra_files = _require_files(run_dir, ("failure_event.json", "launch.log"))
        infra_files["source_identity.json"] = sha256_file(run_dir / "source_identity.json")
        infra_files["result.json"] = sha256_file(result_path)
        file_event = _read_json(run_dir / "failure_event.json")
        if file_event != failure:
            raise IngestionError("failure_event.json disagrees with result.json")
        normalized = {
            "episode_id": scenario_id,
            "policy": policy_name,
            "category": scenario["category"],
            "outcome": "infrastructure_failure",
            "elapsed_sim_s": None,
            "path_length_m": None,
            "time_to_goal_sim_s": None,
            "feasible_reference_path_m": None,
            **{field: None for field in (
                "collision_events", "safety_stops", "velocity_clamps",
                "watchdog_expirations", "stale_sensor_events", "rejected_commands",
                "supervisor_candidate_publish_ticks", "supervisor_action_modification_ticks",
            )},
            "split": expected_split,
            "world_sha256": scenario["world_sha256"],
            "manifest_sha256": config["manifest_sha256"],
            "checkpoint_sha256": checkpoint_sha,
            "run_directory": str(run_dir),
            "boot_id": result["boot_id"],
        }
        receipt = {
            "run_directory": str(run_dir), "episode_id": scenario_id,
            "policy": policy_name, "outcome": "infrastructure_failure",
            "boot_id": result["boot_id"], "world_sha256": scenario["world_sha256"],
            "manifest_sha256": config["manifest_sha256"],
            "frozen_config_sha256": config["frozen_config_sha256"],
            "checkpoint_sha256": checkpoint_sha, "evidence_sha256": infra_files,
        }
        return normalized, receipt

    if not isinstance(episode, dict):
        raise IngestionError("completed navigation result is missing episode metrics")
    if result.get("result") != "PASS":
        raise IngestionError("completed episode must retain runner result PASS")
    outcome = episode.get("outcome")
    if outcome not in {"success", "collision", "timeout", "safety_abort"}:
        raise IngestionError(f"unsupported or unclassified episode outcome: {outcome!r}")
    elapsed = _finite(episode.get("elapsed_sim_s"), "episode elapsed_sim_s")

    evidence_hashes = _require_files(run_dir, CORE_EPISODE_FILES + method_files)
    evidence_hashes["result.json"] = sha256_file(result_path)
    result_boot = result.get("boot_id")
    if not isinstance(result_boot, str) or not result_boot:
        raise IngestionError("result boot_id is required")
    arm = result.get("arm")
    if (not isinstance(arm, dict) or arm.get("supervisor_accepted") is not True
            or arm.get("gazebo_accepted") is not True):
        raise IngestionError("completed episode lacks accepted explicit supervisor and watchdog arm")
    epoch = arm.get("epoch")
    if isinstance(epoch, bool) or not isinstance(epoch, int) or epoch < 0:
        raise IngestionError("arm epoch is invalid")
    worker_trace = None
    if policy_name in {"ppo", "sac"}:
        worker_trace = _validate_policy_evidence(
            run_dir, result_boot, policy, config["common_caps"]
        )

    owner = result.get("supervisor_owner")
    publishers = result.get("ros_final_publishers")
    bridge_subscribers = result.get("ros_final_bridge_subscribers")
    identity = _read_json(run_dir / "supervisor_identity.json")
    if (not isinstance(owner, dict) or not isinstance(publishers, list) or len(publishers) != 1
            or not isinstance(bridge_subscribers, list) or len(bridge_subscribers) != 1):
        raise IngestionError("final command path must have one supervisor publisher and one bridge subscriber")
    publisher = publishers[0]
    bridge = bridge_subscribers[0]
    command_type = publisher.get("type")
    if (publisher.get("node") != "command_safety_supervisor"
            or command_type not in {"geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"}
            or publisher.get("gid") != owner.get("gid")
            or bridge.get("node") != "qualification_command_bridge"
            or bridge.get("type") != command_type
            or owner.get("pid") != identity.get("pid")
            or owner.get("start_ticks") != identity.get("start_ticks")
            or owner.get("gid") != identity.get("gid")
            or owner.get("boot") != result_boot):
        raise IngestionError("final command ownership does not match live supervisor identity evidence")

    watchdog = _read_jsonl(run_dir / "watchdog.jsonl")
    supervisor = _read_jsonl(run_dir / "supervisor.jsonl")
    if any(row.get("clock") != "CLOCK_MONOTONIC" or row.get("boot_id") != result_boot
           for row in watchdog):
        raise IngestionError("watchdog trace contains a different boot or clock domain")
    if any(row.get("boot_id") != result_boot for row in supervisor):
        raise IngestionError("supervisor trace contains a different boot")
    plugin_identity = _read_json(run_dir / "loaded_plugin_identity.json")
    watchdog_pid = plugin_identity.get("process_identity", {}).get("pid")
    mapped_library_path = plugin_identity.get("mapped_library_path")
    mapped_library_sha = plugin_identity.get("mapped_library_sha256")
    if not isinstance(mapped_library_path, str) or not isinstance(mapped_library_sha, str):
        raise IngestionError("loaded watchdog library identity is incomplete")
    mapped_library = Path(mapped_library_path)
    if not mapped_library.is_file() or sha256_file(mapped_library) != mapped_library_sha:
        raise IngestionError("loaded watchdog library has changed since the recorded run")
    watchdog_completion = result.get("watchdog_trace_completion")
    if (not isinstance(watchdog_completion, dict) or watchdog_completion.get("verified") is not True
            or watchdog_completion.get("forced_teardown") is not False
            or watchdog_completion.get("boot_id") != result_boot
            or watchdog_completion.get("process_id") != watchdog_pid
            or any(row.get("pid") != watchdog_pid for row in watchdog)):
        raise IngestionError("watchdog trace completion or process identity is invalid")
    wd_summary = _read_json(run_dir / "watchdog.jsonl.summary.json")
    if (wd_summary.get("pid") != watchdog_pid or wd_summary.get("boot_id") != result_boot
            or wd_summary.get("dropped") != 0 or wd_summary.get("writer_joined") is not True
            or wd_summary.get("written_through_sequence") != watchdog[-1].get("sequence")):
        raise IngestionError("watchdog trace summary is incomplete or mismatched")
    wd_sequences = [row.get("sequence") for row in watchdog]
    if (any(isinstance(seq, bool) or not isinstance(seq, int) for seq in wd_sequences)
            or len(set(wd_sequences)) != len(wd_sequences)
            or wd_sequences != sorted(wd_sequences)):
        raise IngestionError("watchdog event sequence is duplicated or out of order")

    cleanup = _read_json(run_dir / "simulation.cleanup.json")
    remaining_members = cleanup.get("remaining_live_members")
    if not isinstance(remaining_members, list) or remaining_members:
        raise IngestionError("simulation cleanup did not verify an empty process group")

    provenance_rows = [row for row in supervisor if row.get("event") == "runtime_source_provenance"]
    remote_downstream_rows = [
        row for row in supervisor if row.get("event") == "downstream_status"
    ]
    supervisor_owned_rows = [
        row for row in supervisor if row.get("event") != "downstream_status"
    ]
    if (len(provenance_rows) != 1 or provenance_rows[0].get("pid") != owner.get("pid")
            or provenance_rows[0].get("supervisor_source_sha256") is None
            or any(row.get("pid") != owner.get("pid") for row in supervisor_owned_rows)
            or any(row.get("pid") != watchdog_pid or row.get("boot_id") != result_boot
                   for row in remote_downstream_rows)):
        raise IngestionError("supervisor trace process provenance is missing or inconsistent")
    supervisor_summary = _read_json(run_dir / "supervisor.jsonl.summary.json")
    if (supervisor_summary.get("pid") != owner.get("pid")
            or supervisor_summary.get("boot_id") != result_boot
            or supervisor_summary.get("dropped") != 0
            or supervisor_summary.get("completed") is not True
            or supervisor_summary.get("error") is not None
            or supervisor_summary.get("written") != len(supervisor)):
        raise IngestionError("supervisor trace summary is incomplete or mismatched")
    action_tick_count = None
    action_modification_count = None
    if policy_name in {"ppo", "sac"} and worker_trace is not None:
        action_tick_count, action_modification_count = _supervisor_action_metrics(
            worker_trace, supervisor, boot_id=result_boot,
            worker_pid=policy["worker_identity"]["pid"],
            supervisor_pid=owner["pid"], expected_epoch=epoch,
        )

    arm_events = [row for row in watchdog if row.get("event") == "armed"]
    if len(arm_events) != 1 or arm_events[0].get("epoch") != epoch:
        raise IngestionError("watchdog trace must contain one arm event in the current epoch")
    if any(row.get("event") == "watchdog_expired" for row in watchdog) and outcome == "success":
        raise IngestionError("an episode with watchdog expiration cannot be ingested as success")
    lease_limit_ms = float(config["runtime_contract"]["safety"]["watchdog_wall_s"]) * 1000
    max_command_age_ms = -math.inf
    for row in watchdog:
        if row.get("event") == "command_receive":
            age_ms = _finite(row.get("command_age_ms"), "watchdog command_age_ms")
            if age_ms != -1:
                max_command_age_ms = max(max_command_age_ms, age_ms)
                if age_ms > lease_limit_ms and outcome != "safety_abort":
                    raise IngestionError("watchdog command age exceeded the frozen wall-time lease")
    has_watchdog_expiration = any(row.get("event") == "watchdog_expired" for row in watchdog)
    if (math.isfinite(max_command_age_ms) and max_command_age_ms > lease_limit_ms
            and not (outcome == "safety_abort" and has_watchdog_expiration)):
        raise IngestionError("over-age command lease is not accounted for as a watchdog safety abort")

    episode_rows = _read_csv(
        run_dir / "episode_trajectory.csv",
        ("receipt_monotonic_s", "simulation_time_s", "gt_x_m", "gt_y_m",
         "odom_linear_mps", "odom_angular_radps", "goal_distance_m", "goal_hold_sim_s",
         "path_length_m", "outcome"),
    )
    final_rows = _read_csv(run_dir / "final_commands.csv", ("receipt_wall", "linear_x", "angular_z"))
    gt_rows = _read_csv(
        run_dir / "gazebo_trajectory.csv",
        ("receipt_wall", "sim_time_s", "epoch", "state", "wheel_targets_zero", "x", "y", "yaw"),
    )
    odom_rows = _read_csv(
        run_dir / "odometry_samples.csv",
        ("receipt_wall", "odometry_sim_time_s", "x", "y", "yaw", "linear_mps", "angular_radps"),
    )
    # Existing traces spell angular velocity angular_radps.
    if not odom_rows:
        raise IngestionError("odometry trace has no samples")
    scan_rows = _read_csv(run_dir / "scan_samples.csv", ("receipt_wall", "scan_sim_time_s", "ray_count"))
    tf_rows = _read_csv(run_dir / "tf_samples.csv", ("receipt_wall", "tf_sim_time_s"))
    tf_pair_rows = _read_csv(
        run_dir / "tf_pair_samples.csv",
        ("receipt_wall", "parent_frame", "child_frame", "transform_sim_time_s",
         "clock_sim_time_s", "clock_minus_transform_s"),
    )
    clock_rows = _read_csv(run_dir / "clock_samples.csv", ("receipt_wall", "simulation_time_s"))
    readiness_rows = _read_csv(
        run_dir / "readiness_timeline.csv",
        ("monotonic_wall_s", "phase", "clock_sim_s", "scan_sim_s", "odom_sim_s",
         "latest_tf_stamp_diagnostic_s", "watchdog_source_wall_s", "watchdog_sim_s",
         "watchdog_source_age_ms", "clock_minus_watchdog_sim_s", "failures"),
    )
    watchdog_status_rows = _read_csv(
        run_dir / "watchdog_status.csv", ("receipt_wall", "status")
    )
    contact_rows = _read_csv(
        run_dir / "contact_events.csv",
        ("receipt_monotonic_s", "topic", "pair_index", "collision_a", "collision_b",
         "unexpected_robot_contact"),
        allow_header_only=True,
    )
    _validate_timeline(episode_rows, "receipt_monotonic_s", "episode trajectory")
    _validate_timeline(episode_rows, "simulation_time_s", "episode trajectory")
    _validate_timeline(final_rows, "receipt_wall", "final commands")
    _validate_timeline(gt_rows, "receipt_wall", "Gazebo trajectory")
    _validate_timeline(gt_rows, "sim_time_s", "Gazebo trajectory")
    _validate_timeline(odom_rows, "receipt_wall", "odometry")
    _validate_timeline(odom_rows, "odometry_sim_time_s", "odometry")
    _validate_timeline(scan_rows, "receipt_wall", "scan")
    _validate_timeline(scan_rows, "scan_sim_time_s", "scan")
    _validate_timeline(tf_rows, "receipt_wall", "TF")
    # A TFMessage may contain transforms from several independent broadcasters.
    # The per-message max stamp is diagnostic only and can move backward when a
    # later message contains a slower-updating frame pair. Validate its numeric
    # integrity, then validate authoritative transform stamps per frame pair.
    for row in tf_rows:
        _finite_csv(row["tf_sim_time_s"], "TF.tf_sim_time_s")
    _validate_timeline(tf_pair_rows, "receipt_wall", "paired TF")
    _validate_grouped_timeline(
        tf_pair_rows,
        "transform_sim_time_s",
        "paired TF",
        ("parent_frame", "child_frame"),
    )
    _validate_timeline(clock_rows, "receipt_wall", "clock")
    _validate_timeline(clock_rows, "simulation_time_s", "clock")
    _validate_tf_clock_pairs(tf_pair_rows, clock_rows)
    _validate_timeline(readiness_rows, "monotonic_wall_s", "readiness")
    _validate_timeline(watchdog_status_rows, "receipt_wall", "watchdog status")
    configured_scan_rate = _finite(result.get("qualification_scan_hz"),
                                   "result qualification_scan_hz")
    if configured_scan_rate != config["sensor_rate_hz"]:
        raise IngestionError("run LiDAR rate does not match the frozen working profile")
    for row in scan_rows:
        rays = _finite_csv(row["ray_count"], "scan ray_count")
        if rays != config["sensor_ray_count"]:
            raise IngestionError("scan ray count does not match the frozen sensor contract")
    scan_sim_times = [_finite_csv(row["scan_sim_time_s"], "scan simulation timestamp")
                      for row in scan_rows]
    scan_intervals = [right - left for left, right in zip(scan_sim_times, scan_sim_times[1:])
                      if right > left]
    if not scan_intervals:
        raise IngestionError("scan trace cannot establish an observed update rate")
    measured_scan_rate = 1.0 / statistics.median(scan_intervals)
    if abs(measured_scan_rate - configured_scan_rate) > (
        configured_scan_rate * config["scan_rate_relative_tolerance"]
    ):
        raise IngestionError(
            f"observed LiDAR simulation rate {measured_scan_rate:.3f} Hz differs from "
            f"configured {configured_scan_rate:.3f} Hz"
        )
    for row in final_rows:
        linear = _finite_csv(row["linear_x"], "final command linear_x")
        angular = _finite_csv(row["angular_z"], "final command angular_z")
        if abs(linear) > config["common_caps"]["linear_mps"] + 1e-9:
            raise IngestionError("final linear command exceeds the frozen action limit")
        if abs(angular) > config["common_caps"]["angular_radps"] + 1e-9:
            raise IngestionError("final angular command exceeds the frozen action limit")

    unexpected_contact_receipts = []
    for index, row in enumerate(contact_rows, start=2):
        recorded = (row["unexpected_robot_contact"] or "").strip().lower()
        if recorded not in {"true", "false", "1", "0"}:
            raise IngestionError(f"invalid contact flag on contact_events.csv line {index}")
        collisions = (row["collision_a"], row["collision_b"])
        if any(not value or not value.strip() for value in collisions):
            raise IngestionError(f"missing collision name on contact_events.csv line {index}")
        unexpected = unexpected_robot_contact(*collisions)
        if unexpected != (recorded in {"true", "1"}):
            raise IngestionError(f"contact flag disagrees with collision names on contact_events.csv line {index}")
        if unexpected:
            unexpected_contact_receipts.append(
                _finite_csv(row["receipt_monotonic_s"], "unexpected contact receipt")
            )
    unexpected_contacts = len(unexpected_contact_receipts)
    if outcome == "collision" and unexpected_contacts == 0:
        raise IngestionError("collision outcome lacks recorded unexpected contact evidence")
    if outcome == "success" and unexpected_contacts:
        raise IngestionError("successful outcome contains unexpected robot contact")

    terminal_types = ({"episode_timeout"} if outcome == "timeout" else
                      {"estop_request", "watchdog_expired"} if outcome == "safety_abort" else
                      {"estop_request"})
    terminal_events = [row for row in watchdog if row.get("event") in terminal_types]
    if not terminal_events:
        raise IngestionError(f"watchdog trace is missing terminal event in {sorted(terminal_types)}")
    terminal = terminal_events[-1]
    if terminal.get("epoch") != epoch or terminal.get("pid") != watchdog_pid:
        raise IngestionError("terminal stop event belongs to a different process or epoch")
    if outcome == "timeout":
        timeout_s = _finite(scenario.get("timeout_sim_s"), "manifest timeout_sim_s")
        start_sim_s = _finite(episode.get("start_sim_time_s"), "episode start_sim_time_s")
        if abs(_finite(episode.get("timeout_sim_s"), "episode timeout_sim_s") - timeout_s) > 1e-9:
            raise IngestionError("episode timeout does not match the frozen scenario")
        if elapsed < timeout_s:
            raise IngestionError("timeout outcome occurred before the frozen simulation deadline")
        try:
            benchmark_timeout_wall_s_from_event(
                terminal,
                expected_boot_id=result_boot,
                expected_epoch=epoch,
                expected_process_id=watchdog_pid,
                episode_start_sim_s=start_sim_s,
                timeout_sim_s=timeout_s,
            )
        except ValueError as exc:
            raise IngestionError(f"watchdog timeout event is invalid: {exc}") from exc
    terminal_wall_s = _finite(terminal.get("monotonic_ns"), "terminal monotonic_ns") / 1e9
    arm_wall_s = _finite(arm_events[0].get("monotonic_ns"), "arm monotonic_ns") / 1e9
    scan_receipt_times = [_finite_csv(row["receipt_wall"], "scan receipt wall time")
                          for row in scan_rows]
    clock_receipt_times = [_finite_csv(row["receipt_wall"], "clock receipt wall time")
                           for row in clock_rows]
    armed_clock_times = [wall for wall in clock_receipt_times
                         if arm_wall_s <= wall <= terminal_wall_s]
    if not armed_clock_times:
        raise IngestionError("clock trace has no sample in the armed episode window")
    scan_receipt_ages = []
    for wall in armed_clock_times:
        index = bisect.bisect_right(scan_receipt_times, wall) - 1
        if index < 0:
            raise IngestionError("no observed scan precedes a clock sample in the armed window")
        age = wall - scan_receipt_times[index]
        scan_receipt_ages.append(age)
    maximum_scan_receipt_age = max(scan_receipt_ages)
    if maximum_scan_receipt_age > config["maximum_sensor_age_wall_s"]:
        raise IngestionError(
            f"latest observed scan receipt age {maximum_scan_receipt_age:.6f}s exceeds "
            f"the frozen {config['maximum_sensor_age_wall_s']:.3f}s limit"
        )
    if any(_finite_csv(row["epoch"], "Gazebo trajectory epoch") != epoch for row in gt_rows):
        raise IngestionError("Gazebo trajectory contains samples from a different clock epoch")
    if gt_rows[-1]["wheel_targets_zero"].strip().lower() not in {"true", "1"}:
        raise IngestionError("Gazebo ground truth does not confirm zero wheel targets at termination")
    for label, rows, field in (
        ("scan", scan_rows, "receipt_wall"), ("odometry", odom_rows, "receipt_wall"),
        ("TF", tf_pair_rows, "receipt_wall"), ("clock", clock_rows, "receipt_wall"),
    ):
        if not any(arm_wall_s <= _finite_csv(row[field], f"{label}.{field}") <= terminal_wall_s
                   for row in rows):
            raise IngestionError(f"{label} evidence has no sample in the armed episode window")
    last_status = watchdog_status_rows[-1]["status"]
    expected_status_tokens = (
        f"boot={result_boot}", f"epoch={epoch}", f"pid={watchdog_pid}",
        "wheel_targets_zero=true",
    )
    last_status_wall_s = _finite_csv(
        watchdog_status_rows[-1]["receipt_wall"], "watchdog status receipt_wall"
    )
    if (last_status_wall_s < terminal_wall_s
            or any(token not in last_status for token in expected_status_tokens)
            or not any(state in last_status for state in
                       ("emergency_stop", "watchdog_expired", "episode_timeout"))):
        raise IngestionError("final downstream watchdog status is stale or does not confirm zero targets")
    if any(
        _finite_csv(row["receipt_wall"], "final command receipt_wall") >= terminal_wall_s
        and (_finite_csv(row["linear_x"], "final command linear_x") != 0.0
             or _finite_csv(row["angular_z"], "final command angular_z") != 0.0)
        for row in final_rows
    ):
        raise IngestionError("nonzero final command was published after the terminal stop event")
    if result.get("nonzero_final_commands_after_terminal", 0) != 0:
        raise IngestionError("result reports nonzero final output after terminal stop")

    stop_metrics = result.get("stop_metrics")
    if not isinstance(stop_metrics, dict):
        raise IngestionError("episode is missing measured stopping metrics")
    stop_gazebo = _finite(stop_metrics.get("stop_gazebo_wall_s"), "Gazebo stop latency")
    stop_odom = _finite(stop_metrics.get("stop_odom_wall_s"), "odometry stop latency")
    stop_limit = float(config["runtime_contract"]["safety"]["stop_acceptance_wall_s"])
    if max(stop_gazebo, stop_odom) > stop_limit:
        raise IngestionError("measured stopping exceeded the frozen stop-acceptance limit")
    stopped_linear_limit = float(config["protocol"]["episode"]["stopped_linear_velocity_threshold_mps"])
    stopped_angular_limit = float(config["protocol"]["episode"]["stopped_angular_velocity_threshold_radps"])
    if (abs(_finite(stop_metrics.get("final_odom_mps"), "final odometry linear velocity"))
            > stopped_linear_limit
            or abs(_finite(stop_metrics.get("final_odom_radps"),
                           "final odometry angular velocity")) > stopped_angular_limit):
        raise IngestionError("terminal robot velocity exceeds the stopped-state thresholds")

    start_pose = result.get("start_pose_world")
    goal_pose = result.get("goal_pose_world")
    if not isinstance(start_pose, dict) or not isinstance(goal_pose, dict):
        raise IngestionError("result is missing recorded start or goal pose")
    for actual, expected, label in (
        (start_pose, scenario["start_pose"], "start_pose_world"),
        (goal_pose, scenario["goal_pose"], "goal_pose_world"),
    ):
        keys = ("x", "y") + (("yaw",) if label == "start_pose_world" else ())
        if any(abs(_finite(actual.get(key), f"{label}.{key}")
                   - _finite(expected.get(key), f"manifest {label}.{key}")) > 1e-6
               for key in keys):
            raise IngestionError(f"recorded {label} does not match the frozen scenario")
    if abs(_finite(episode.get("goal_tolerance_m"), "episode goal tolerance")
           - _finite(scenario.get("goal_tolerance_m"), "manifest goal tolerance")) > 1e-9:
        raise IngestionError("episode goal tolerance does not match the frozen scenario")
    reference_path = _finite(scenario.get("feasible_reference_path_m"),
                             "manifest feasible_reference_path_m")
    if reference_path <= 0.0:
        raise IngestionError("manifest feasible reference path must be positive")

    path_length = _finite(episode.get("path_length_m"), "episode path_length_m")
    time_to_goal = episode.get("time_to_goal_sim_s")
    if outcome == "success":
        if result.get("goal_reached") is not True or result.get("goal_completion_status") != "success":
            raise IngestionError("success outcome lacks explicit goal completion")
        if _finite(episode.get("goal_hold_sim_s"), "goal hold") < float(
            config["protocol"]["episode"]["goal_hold_duration_sim_s"]
        ):
            raise IngestionError("success outcome lacks the required stopped goal hold")
        if time_to_goal is None:
            raise IngestionError("success outcome has no time_to_goal_sim_s")
        time_to_goal = _finite(time_to_goal, "episode time_to_goal_sim_s")
        tolerance = _finite(scenario["goal_tolerance_m"], "manifest goal tolerance")
        if _finite(episode.get("goal_distance_m"), "final goal distance") > tolerance:
            raise IngestionError("success outcome ends outside the frozen goal tolerance")
        timeout_s = _finite(scenario.get("timeout_sim_s"), "manifest timeout_sim_s")
        if abs(_finite(episode.get("timeout_sim_s"), "episode timeout_sim_s") - timeout_s) > 1e-9:
            raise IngestionError("episode timeout does not match the frozen scenario")
        if round(elapsed * 1e9) >= round(timeout_s * 1e9):
            raise IngestionError("success outcome reached the frozen simulation deadline")
        if time_to_goal < 0.0 or abs(time_to_goal - elapsed) > 1e-9:
            raise IngestionError("success time to goal disagrees with terminal elapsed time")
    elif result.get("goal_reached") is True:
        raise IngestionError("non-success outcome is incorrectly marked goal_reached")

    last_episode_row = episode_rows[-1]
    if outcome in {"timeout", "safety_abort"} and unexpected_contact_receipts:
        terminal_receipt = _finite_csv(
            last_episode_row["receipt_monotonic_s"], "episode terminal receipt"
        )
        if min(unexpected_contact_receipts) <= terminal_receipt:
            raise IngestionError("observed preterminal contact conflicts with terminal outcome")
    if last_episode_row["outcome"] != outcome:
        raise IngestionError("episode trajectory terminal outcome disagrees with result.json")
    recorded_path = _finite_csv(last_episode_row["path_length_m"], "trajectory path length")
    if abs(recorded_path - path_length) > .01:
        raise IngestionError("episode path length disagrees with trajectory evidence")
    trajectory_goal_distance = _finite_csv(
        last_episode_row["goal_distance_m"], "trajectory terminal goal distance"
    )
    episode_goal_distance = _finite(episode.get("goal_distance_m"), "episode goal distance")
    trajectory_goal_hold = _finite_csv(
        last_episode_row["goal_hold_sim_s"], "trajectory terminal goal hold"
    )
    episode_goal_hold = _finite(episode.get("goal_hold_sim_s"), "episode goal hold")
    if abs(trajectory_goal_distance - episode_goal_distance) > .01:
        raise IngestionError("terminal goal distance disagrees between trajectory and result")
    if outcome == "success" and abs(trajectory_goal_hold - episode_goal_hold) > .02:
        raise IngestionError("terminal goal hold disagrees between trajectory and result")
    trajectory_start_sim = _finite_csv(episode_rows[0]["simulation_time_s"],
                                       "trajectory start simulation time")
    trajectory_end_sim = _finite_csv(last_episode_row["simulation_time_s"],
                                     "trajectory terminal simulation time")
    if abs((trajectory_end_sim - trajectory_start_sim) - elapsed) > .1:
        raise IngestionError("episode elapsed time disagrees with trajectory timestamps")
    if outcome == "success":
        start_sim = _finite(episode.get("start_sim_time_s"), "episode start_sim_time_s")
        if round(trajectory_end_sim * 1e9) >= round(start_sim * 1e9) + round(timeout_s * 1e9):
            raise IngestionError("success trajectory reached the frozen simulation deadline")
        if (abs(_finite_csv(last_episode_row["odom_linear_mps"], "terminal odometry linear speed"))
                > config["protocol"]["episode"]["stopped_linear_velocity_threshold_mps"]
                or abs(_finite_csv(last_episode_row["odom_angular_radps"],
                                   "terminal odometry angular speed"))
                > config["protocol"]["episode"]["stopped_angular_velocity_threshold_radps"]):
            raise IngestionError("successful goal hold trajectory was not stopped")

    event_rows = [row for row in supervisor if row.get("event") == "supervisor_decision"]
    stale_events = sum(
        any(token in str(row.get("reason", "")).lower() for token in ("stale", "invalid"))
        for row in event_rows
    )
    rejected = sum("reject" in str(row.get("event", "")).lower() for row in supervisor)
    watchdog_expirations = sum(row.get("event") == "watchdog_expired" for row in watchdog)
    normalized = {
        "episode_id": scenario_id,
        "policy": policy_name,
        "category": scenario["category"],
        "outcome": outcome,
        "elapsed_sim_s": elapsed,
        "path_length_m": path_length,
        "time_to_goal_sim_s": time_to_goal,
        "feasible_reference_path_m": scenario.get("feasible_reference_path_m"),
        "collision_events": None,
        "observed_collision_event_count": unexpected_contacts,
        "contact_transport_completeness": "unverified",
        "safety_stops": sum(row.get("event") in {
            "estop_request", "episode_timeout", "watchdog_expired"
        }
                             for row in watchdog),
        "velocity_clamps": None,
        "supervisor_candidate_publish_ticks": action_tick_count,
        "supervisor_action_modification_ticks": action_modification_count,
        "watchdog_expirations": watchdog_expirations,
        "stale_sensor_events": stale_events,
        "rejected_commands": rejected,
        "split": expected_split,
        "world_sha256": scenario["world_sha256"],
        "manifest_sha256": config["manifest_sha256"],
        "checkpoint_sha256": checkpoint_sha,
        "source_tree_sha256": source_identity["working_tree_source_sha256"],
        "dirty_patch_sha256": source_identity["dirty_patch_sha256"],
        "qualification_scan_hz": configured_scan_rate,
        "measured_scan_sim_hz": measured_scan_rate,
        "maximum_scan_receipt_age_wall_s": maximum_scan_receipt_age,
        "method_config_sha256": config_sha,
        "frozen_config_sha256": config["frozen_config_sha256"],
        "run_directory": str(run_dir),
        "boot_id": result_boot,
        "epoch": epoch,
    }
    receipt = {
        "run_directory": str(run_dir), "episode_id": scenario_id,
        "policy": policy_name, "category": scenario["category"],
        "split": expected_split, "outcome": outcome, "boot_id": result_boot,
        "epoch": epoch, "supervisor_pid": owner["pid"], "watchdog_pid": watchdog_pid,
        "manifest_sha256": config["manifest_sha256"],
        "frozen_config_sha256": config["frozen_config_sha256"],
        "world_sha256": scenario["world_sha256"],
        "checkpoint_sha256": checkpoint_sha, "method_config_sha256": config_sha,
        "source_tree_sha256": source_identity["working_tree_source_sha256"],
        "dirty_patch_sha256": source_identity["dirty_patch_sha256"],
        "max_watchdog_command_age_ms": (
            max_command_age_ms if math.isfinite(max_command_age_ms) else None
        ),
        "stop_latency_s": {"gazebo": stop_gazebo, "odometry": stop_odom},
        "observed_collision_event_count": unexpected_contacts,
        "contact_transport_completeness": "unverified",
        "evidence_sha256": evidence_hashes,
    }
    return normalized, receipt


def _validate_completed_attempt_evidence(
    plan: dict[str, Any], plan_path: Path, receipts: list[dict[str, Any]],
) -> None:
    """Bind the final export to successful attempts and the evidence they accepted."""
    try:
        ledger = read_attempt_ledger(plan_path.resolve().parent / "attempts.jsonl",
                                     plan["plan_sha256"])
        require_complete_plan_ledger(plan, ledger)
    except LedgerError as exc:
        raise IngestionError(f"held-out attempt ledger is incomplete or invalid: {exc}") from exc
    for receipt in receipts:
        entry_id = receipt["benchmark_entry_id"]
        state = ledger["states"][entry_id]
        if state["adopted"]:
            # Frozen adoption identity and result hash were checked during ingestion.
            continue
        finish = state["finish"]["payload"]
        hashes = receipt["evidence_sha256"]
        if (finish.get("run_directory") != receipt["run_directory"]
                or finish.get("result_json_sha256") != hashes["result.json"]
                or ("evidence_sha256" in finish and finish["evidence_sha256"] != hashes)):
            raise IngestionError(f"held-out evidence differs from the successful attempt ledger: {entry_id}")


def _ledger_backed_partial_coverage(plan: dict[str, Any], plan_path: Path,
                                    rows: list[dict[str, Any]],
                                    receipts: list[dict[str, Any]],
                                    scenarios: dict[str, Any]) -> dict[str, Any]:
    """Count actual starts separately from validated navigation or failure bundles."""
    try:
        ledger = read_attempt_ledger(plan_path.resolve().parent / "attempts.jsonl",
                                     plan["plan_sha256"])
    except LedgerError as exc:
        raise IngestionError(f"invalid partial campaign ledger: {exc}") from exc
    entries = {entry["entry_id"]: entry for entry in plan["entries"]}
    states = ledger["states"]
    if not states.keys() <= entries.keys():
        raise IngestionError("partial campaign ledger contains entries outside the frozen schedule")
    ingested = {row["benchmark_entry_id"]: (row, receipt)
                for row, receipt in zip(rows, receipts, strict=True)}
    coverage = {}
    failed_attempts = []
    for entry_id, entry in entries.items():
        scenario = scenarios.get(entry["scenario_id"])
        if scenario is None:
            raise IngestionError(f"partial campaign scenario is absent from the frozen manifest: {entry_id}")
        key = (entry["method"], scenario["category"])
        counts = coverage.setdefault(key, {
            "scheduled": 0, "attempted": 0, "terminal_attempts": 0, "ledger_failed": 0,
            "adopted": 0, "valid_navigation": 0, "validated_infrastructure_failure": 0,
            "attempted_without_validated_bundle": 0,
        })
        counts["scheduled"] += 1
        state = states.get(entry_id, {})
        attempted = state.get("started", False)
        finished = state.get("finished", False)
        adopted = state.get("adopted", False)
        finish = state["finish"]["payload"] if finished else {}
        counts["attempted"] += attempted
        counts["terminal_attempts"] += finished
        counts["ledger_failed"] += finish.get("result_status") == "FAIL"
        counts["adopted"] += adopted
        if finish.get("result_status") == "FAIL":
            failed_attempts.append({
                "entry_id": entry_id,
                "policy": entry["method"],
                "scenario_id": entry["scenario_id"],
                "category": scenario["category"],
                "reason": finish.get("reason"),
                "finish_event_sha256": state["finish"]["event_sha256"],
                "launcher_log_sha256": finish.get("launcher_log_sha256"),
                "result_json_sha256": finish.get("result_json_sha256"),
                "watchdog_jsonl_sha256": finish.get("watchdog_jsonl_sha256"),
                "has_validated_bundle": entry_id in ingested,
            })
        if entry_id not in ingested:
            counts["attempted_without_validated_bundle"] += attempted
            continue
        row, receipt = ingested[entry_id]
        infra = row["outcome"] == "infrastructure_failure"
        hashes = receipt["evidence_sha256"]
        if adopted:
            payload = state["adoption"]["payload"]
            matches = (row["result_provenance"] == "adopted_prior_attempt" and not infra
                       and payload.get("result_sha256") == hashes["result.json"])
        else:
            matches = (finished and row["result_provenance"] == "current_plan_attempt"
                       and finish.get("result_status") == ("FAIL" if infra else "PASS")
                       and finish.get("run_directory") == receipt["run_directory"]
                       and finish.get("result_json_sha256") == hashes["result.json"]
                       and finish.get("evidence_sha256", hashes) == hashes
                       and finish.get("outcome") in (None, row["outcome"]))
        if not matches:
            raise IngestionError(f"partial campaign bundle differs from its terminal ledger: {entry_id}")
        counts["validated_infrastructure_failure" if infra else "valid_navigation"] += 1
    return {
        "ledger_head_sha256": ledger["last_hash"],
        "failed_attempts": failed_attempts,
        "by_method_category": [
            {"policy": method, "category": category, **counts}
            for (method, category), counts in sorted(coverage.items())
        ],
    }


def ingest_navigation_runs(
    run_directories: Iterable[Path],
    *,
    workspace_root: Path,
    scenario_manifest: Path,
    policy_manifest: Path,
    protocol: Path,
    runtime_contract: Path,
    expected_split: str,
    benchmark_plan_path: Path | None = None,
    require_complete_coverage: bool = False,
    allow_historical_source_for_revalidation: bool = False,
    ledger_backed_partial: bool = False,
) -> dict[str, Any]:
    """Validate every run, then return normalized rows, aggregates, and receipts."""
    if expected_split not in {"validation", "held_out_test"}:
        raise IngestionError("expected_split must be validation or held_out_test")
    if expected_split == "held_out_test" and benchmark_plan_path is None:
        raise IngestionError("held-out ingestion requires the immutable benchmark plan")
    if require_complete_coverage and (expected_split != "held_out_test" or benchmark_plan_path is None):
        raise IngestionError("complete coverage is only valid with a held-out benchmark plan")
    if ledger_backed_partial and (expected_split != "held_out_test" or require_complete_coverage):
        raise IngestionError("ledger-backed partial coverage requires partial held-out ingestion")
    benchmark_plan = None
    if benchmark_plan_path is not None:
        try:
            benchmark_plan = load_benchmark_plan(benchmark_plan_path)
            validate_plan_current(benchmark_plan, workspace_root,
                                  compare_source=not allow_historical_source_for_revalidation)
        except BenchmarkPlanError as exc:
            raise IngestionError(f"held-out benchmark plan is invalid or stale: {exc}") from exc
        expected_config_paths = benchmark_plan.get("config_paths", {})
        supplied = {
            "scenario_manifest": scenario_manifest,
            "policy_manifest": policy_manifest,
            "protocol": protocol,
            "runtime_contract": runtime_contract,
        }
        for key, value in supplied.items():
            if Path(value).resolve() != Path(expected_config_paths.get(key, "")).resolve():
                raise IngestionError(f"held-out ingestion {key} differs from its frozen plan")
    config = _load_frozen_config(
        workspace_root, scenario_manifest, policy_manifest, protocol, runtime_contract
    )
    complete = benchmark_plan is not None and require_complete_coverage
    support_spec = config["protocol"]["benchmark"].get("review_analysis_supports")
    supports = (
        _load_prespecified_supports(workspace_root, support_spec, benchmark_plan)
        if complete and support_spec is not None else None
    )
    normalized: list[dict[str, Any]] = []
    receipts: list[dict[str, Any]] = []
    identities: set[tuple[str, str]] = set()
    plan_records = []
    for path in run_directories:
        row, receipt = _validate_run(path, config, expected_split)
        if benchmark_plan is not None:
            result_document = _read_json(Path(path).resolve() / "result.json")
            entry_id = result_document.get("benchmark_entry_id")
            if not isinstance(entry_id, str):
                raise IngestionError("held-out run lacks frozen plan entry identity")
            try:
                scheduled = get_plan_entry(benchmark_plan, entry_id)
            except BenchmarkPlanError as exc:
                raise IngestionError(f"run references an unknown benchmark entry: {exc}") from exc
            run_path = Path(path).resolve()
            adoption = next(
                (item for item in benchmark_plan.get("adopted_prior_results", [])
                 if item.get("entry_id") == entry_id),
                None,
            )
            result_plan_sha = result_document.get("benchmark_plan_sha256")
            if result_plan_sha == benchmark_plan["plan_sha256"]:
                if adoption is not None:
                    raise IngestionError("adopted schedule entry cannot accept a second execution result")
                if (scheduled.get("method") in {"ppo", "sac"} or benchmark_plan.get("methods") == ["nav2", "sac"]) and benchmark_plan.get("amcl_runtime"):
                    _validate_current_plan_amcl_runtime(
                        result_document, benchmark_plan, workspace_root
                    )
                runtime = result_document.get("nav2_runtime")
                transport = result_document.get("policy_dds_transport")
                transport_hash = (transport["profile_sha256"]
                                  if isinstance(transport, dict)
                                  and transport.get("discovery") == "SYSTEM_DEFAULT"
                                  and transport.get("builtin_transports") == "UDPv4"
                                  and isinstance(transport.get("profile_sha256"), str) else None)
                try:
                    validate_policy_runtime_profile(benchmark_plan, scheduled["method"], {
                        "dds_profile_sha256": transport_hash,
                        "command_source_deadline_ns": result_document.get("command_source_deadline_ns"),
                        "nav2_composed": runtime.get("use_composition") if isinstance(runtime, dict) else None,
                        "software_render_threads": result_document.get("software_render_threads"),
                        "policy_goal_approach_tolerance_m": result_document.get("policy_goal_approach_tolerance_m"),
                    })
                except BenchmarkPlanError as exc:
                    raise IngestionError(str(exc)) from exc
                frozen_source = benchmark_plan.get("source_identity", {})
                result_provenance = "current_plan_attempt"
            elif adoption is not None:
                adopted_path = (Path(workspace_root) / adoption["result_path"]).resolve()
                result_path = (run_path / "result.json").resolve()
                result_sha = sha256_file(result_path)
                if (result_path != adopted_path or result_sha != adoption.get("result_sha256")
                        or result_plan_sha != adoption.get("prior_plan_sha256")):
                    raise IngestionError("prior-plan result does not match the frozen adoption record")
                prior_plan_path = (Path(workspace_root) / adoption["prior_plan_path"]).resolve()
                try:
                    prior_plan = load_benchmark_plan(prior_plan_path)
                    validate_plan_current(prior_plan, workspace_root, compare_source=False)
                    prior_entry = get_plan_entry(prior_plan, adoption["prior_entry_id"])
                except BenchmarkPlanError as exc:
                    raise IngestionError(f"adopted prior plan is invalid: {exc}") from exc
                if (prior_plan["plan_sha256"] != result_plan_sha
                        or prior_entry != scheduled):
                    raise IngestionError("adopted prior schedule differs from the current entry")
                frozen_source = prior_plan.get("source_identity", {})
                result_provenance = "adopted_prior_attempt"
            else:
                raise IngestionError("held-out run plan identity does not match the current frozen plan")
            run_source=result_document.get("source_identity")
            source_keys=("git_head","working_tree_source_sha256","dirty_patch_sha256",
                         "source_status_sha256","tracked_patch_sha256")
            if (not isinstance(run_source,dict)
                    or any(run_source.get(key)!=frozen_source.get(key) for key in source_keys)):
                raise IngestionError("held-out run source identity differs from its frozen plan")
            method_value = result_document.get("navigation_method")
            if method_value is None:
                policy_value = result_document.get("policy")
                method_value = policy_value.get("algorithm") if isinstance(policy_value, dict) else policy_value
            scenario_config=config["scenario_by_id"][row["episode_id"]]
            if (scheduled.get("scenario_id") != row["episode_id"]
                    or scheduled.get("method") != str(method_value).lower()
                    or scheduled.get("world_sha256") != row["world_sha256"]
                    or scheduled.get("map_yaml_sha256")!=scenario_config.get("map_yaml_sha256")
                    or scheduled.get("map_image_sha256")!=scenario_config.get("map_image_sha256")):
                raise IngestionError("held-out run identity differs from its scheduled entry")
            plugin = _read_json(Path(path).resolve() / "loaded_plugin_identity.json") if (
                Path(path).resolve() / "loaded_plugin_identity.json"
            ).is_file() else None
            if plugin is not None:
                expected_plugin = benchmark_plan["runtime_plugin"]
                if (Path(plugin.get("mapped_library_path", "")).resolve()
                        != Path(expected_plugin["path"]).resolve()
                        or plugin.get("mapped_library_sha256") != expected_plugin["sha256"]):
                    raise IngestionError("loaded watchdog plugin differs from the frozen benchmark plan")
            row["benchmark_entry_id"] = entry_id
            row["result_provenance"] = result_provenance
            receipt["benchmark_entry_id"] = entry_id
            receipt["result_provenance"] = result_provenance
            plan_records.append({
                "benchmark_entry_id": entry_id,
                "scenario_id": row["episode_id"],
                "policy": row["policy"],
            })
        identity = (row["policy"], row["episode_id"])
        if identity in identities:
            raise IngestionError(f"duplicate episode for policy: {identity[0]}/{identity[1]}")
        identities.add(identity)
        normalized.append(row)
        receipts.append(receipt)
    if not normalized and not ledger_backed_partial:
        raise IngestionError("at least one run directory is required")
    if benchmark_plan is not None and require_complete_coverage:
        try:
            validate_complete_coverage(benchmark_plan, plan_records)
        except BenchmarkPlanError as exc:
            raise IngestionError(f"held-out benchmark coverage is incomplete or inconsistent: {exc}") from exc
        _validate_completed_attempt_evidence(benchmark_plan, benchmark_plan_path, receipts)
    reporting = config["protocol"].get("acceptance_reporting", {})
    observed_contacts = [
        row["observed_collision_event_count"] for row in normalized
        if "observed_collision_event_count" in row
    ]
    return {
        "contract_status": "working_protocol_unratified",
        "protocol_version": config["protocol"].get("protocol_version"),
        "official_acceptance_specification": config["protocol"].get(
            "official_capstone_acceptance_specification", "unverified"
        ),
        "expected_split": expected_split,
        "scenario_manifest_sha256": config["manifest_sha256"],
        "frozen_config_sha256": config["frozen_config_sha256"],
        "benchmark_plan_sha256": benchmark_plan.get("plan_sha256") if benchmark_plan else None,
        "complete_coverage": bool(benchmark_plan is not None and require_complete_coverage),
        **({"heldout_coverage": _heldout_coverage(benchmark_plan, normalized)}
           if benchmark_plan is not None else {}),
        **({"partial_campaign_ledger": _ledger_backed_partial_coverage(
            benchmark_plan, benchmark_plan_path, normalized, receipts, config["scenario_by_id"])}
           if ledger_backed_partial else {}),
        "episode_rows": normalized,
        "aggregates": aggregate_episodes(normalized),
        "contact_observations": {
            "transport_completeness": "unverified",
            "observed_collision_event_count": sum(observed_contacts) if observed_contacts else None,
            "episodes_with_observed_collision": sum(count > 0 for count in observed_contacts),
            "episode_traces_with_observed_count": len(observed_contacts),
        },
        "paired_success_comparisons": _paired_heldout_report(
            normalized, reporting, complete_coverage=complete,
        ),
        **({"prespecified_sensitivity": _prespecified_sensitivity(
            normalized, supports, reporting,
        )} if supports is not None else {}),
        "receipts": receipts,
    }


def _load_prespecified_supports(
    workspace_root: Path, spec: Any, plan: dict[str, Any],
) -> dict[str, Any]:
    names = {"primary", "geometry_screened", "local_validation_layout_disjoint", "combined"}
    if not isinstance(spec, dict) or not isinstance(spec.get("path"), str):
        raise IngestionError("prespecified held-out support reference is invalid")
    root = workspace_root.resolve()
    path = (root / spec["path"]).resolve()
    if not path.is_relative_to(root) or not path.is_file():
        raise IngestionError("prespecified held-out support file is missing or outside the workspace")
    data = path.read_bytes()
    actual_hash = hashlib.sha256(data).hexdigest()
    if actual_hash != spec.get("sha256"):
        raise IngestionError("prespecified held-out support file differs from the protocol hash")
    try:
        membership = json.loads(data)
    except (ValueError, UnicodeError) as exc:
        raise IngestionError("prespecified held-out support file is not valid JSON") from exc
    counts = spec.get("case_counts")
    if not isinstance(membership, dict) or membership.keys() != names or (
        not isinstance(counts, dict) or counts.keys() != names
    ):
        raise IngestionError("prespecified held-out support names differ from the analysis protocol")
    supports = {}
    for name, ids in membership.items():
        count = counts[name]
        if (
            not isinstance(ids, list) or not ids
            or any(not isinstance(value, str) for value in ids)
            or type(count) is not int or len(ids) != count or len(set(ids)) != count
        ):
            raise IngestionError(f"invalid membership or count for held-out support {name}")
        supports[name] = set(ids)
    entries = plan["entries"]
    primary = supports["primary"]
    geometry = supports["geometry_screened"]
    disjoint = supports["local_validation_layout_disjoint"]
    if (
        primary != {entry["scenario_id"] for entry in entries}
        or not geometry <= primary or not disjoint <= primary
        or supports["combined"] != geometry & disjoint
    ):
        raise IngestionError("prespecified support membership differs from the frozen schedule")
    retained_worlds = {entry["world_sha256"] for entry in entries if entry["scenario_id"] in disjoint}
    excluded_worlds = {entry["world_sha256"] for entry in entries if entry["scenario_id"] not in disjoint}
    if retained_worlds & excluded_worlds:
        raise IngestionError("layout-disjoint support splits a frozen world")
    return {"sha256": actual_hash, "members": supports}


def _prespecified_sensitivity(
    rows: list[dict[str, Any]], supports: dict[str, Any], reporting: dict[str, Any],
) -> dict[str, Any]:
    estimates = {}
    for name, ids in supports["members"].items():
        if name == "primary":
            continue
        subset = [row for row in rows if row["episode_id"] in ids]
        estimates[name] = {
            "scenario_count": len(ids),
            "attempted_method_rows": len(subset),
            "aggregates": aggregate_episodes(subset),
            "paired_success_comparisons": _paired_heldout_report(
                subset, reporting, complete_coverage=True,
            ),
        }
    return {"support_sha256": supports["sha256"], "analyses": estimates}


def _heldout_coverage(plan: dict[str, Any], rows: list[dict[str, Any]]) -> dict[str, Any]:
    """Account for frozen entries separately from valid navigation outcomes."""
    by_entry = {row["benchmark_entry_id"]: row for row in rows}
    methods = {}
    missing = []
    for entry in plan["entries"]:
        method = entry["method"]
        counts = methods.setdefault(method, {
            "scheduled": 0,
            "ingested": 0,
            "valid": 0,
            "infrastructure_failure": 0,
            "adopted_prior_attempt": 0,
            "without_ingested_evidence": 0,
        })
        counts["scheduled"] += 1
        row = by_entry.get(entry["entry_id"])
        if row is None:
            counts["without_ingested_evidence"] += 1
            missing.append(entry["entry_id"])
            continue
        counts["ingested"] += 1
        if row["outcome"] == "infrastructure_failure":
            counts["infrastructure_failure"] += 1
        else:
            counts["valid"] += 1
        if row["result_provenance"] == "adopted_prior_attempt":
            counts["adopted_prior_attempt"] += 1
    return {
        "status": "partial" if missing else "all_entries_ingested",
        "scope": "Validated input bundles only. Missing evidence does not establish execution status.",
        "by_method": methods,
        "entry_ids_without_ingested_evidence": missing,
    }


def _paired_heldout_report(rows: list[dict[str, Any]], reporting: dict[str, Any],
                           *, complete_coverage: bool) -> dict[str, Any]:
    if not complete_coverage:
        return {"status": "not_run", "reason": "Complete held-out coverage is required."}
    methods = {
        method: [row for row in rows if row["policy"] == method]
        for method in sorted({row["policy"] for row in rows})
    }
    if len(methods) < 2:
        return {"status": "not_run", "reason": "At least two methods are required."}

    resamples = reporting.get("paired_bootstrap_resamples", 10_000)
    seed = reporting.get("paired_bootstrap_seed", 0)
    if seed == "record per analysis run":
        seed = 0
    if type(resamples) is not int or resamples < 100:
        raise IngestionError("paired bootstrap resamples must be an integer of at least 100")
    if type(seed) is not int or seed < 0:
        raise IngestionError("paired bootstrap seed must be a non-negative integer")

    comparisons = []
    for method_a, method_b in combinations(methods, 2):
        try:
            estimate = paired_cluster_bootstrap_success_difference(
                methods[method_a], methods[method_b], policy_a=method_a, policy_b=method_b,
                resamples=resamples, seed=seed,
            )
        except InsufficientPairedCoverage as exc:
            comparisons.append({"policy_a": method_a, "policy_b": method_b,
                                "status": "not_estimable", "reason": str(exc), **exc.coverage})
        except ValueError as exc:
            comparisons.append({"policy_a": method_a, "policy_b": method_b,
                                "status": "not_estimable", "reason": str(exc)})
        else:
            comparisons.append({"status": "estimated", **estimate})
    return {"status": "evaluated", "comparisons": comparisons}


def write_ingestion_outputs(result: dict[str, Any], output_dir: Path,
                            input_directories: list[Path]) -> None:
    """Write outputs only to an absent directory outside every input bundle."""
    destination = output_dir.resolve()
    for input_path in input_directories:
        source = input_path.resolve()
        if destination == source or destination.is_relative_to(source):
            raise IngestionError("output directory cannot be inside a source run directory")
        if source.is_relative_to(destination):
            raise IngestionError("output directory cannot contain source run directories")
    if destination.exists():
        raise IngestionError(f"output directory must not already exist: {destination}")
    destination.mkdir(parents=True, mode=0o700)
    rows = result["episode_rows"]
    columns = (
        "episode_id", "policy", "benchmark_entry_id", "result_provenance", "category", "split", "world_sha256", "manifest_sha256",
        "checkpoint_sha256", "method_config_sha256", "outcome", "elapsed_sim_s",
        "time_to_goal_sim_s", "path_length_m", "feasible_reference_path_m",
        "collision_events", "observed_collision_event_count", "contact_transport_completeness",
        "safety_stops", "velocity_clamps", "watchdog_expirations",
        "stale_sensor_events", "rejected_commands", "supervisor_candidate_publish_ticks",
        "supervisor_action_modification_ticks", "boot_id", "epoch", "run_directory",
    )
    with (destination / "episode_metrics.csv").open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    aggregate_document = {key: value for key, value in result.items()
                          if key not in {"episode_rows", "receipts"}}
    (destination / "aggregate_metrics.json").write_text(
        json.dumps(aggregate_document, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    (destination / "validation_receipt.json").write_text(
        json.dumps({"runs": result["receipts"]}, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )


# Legacy public alias retained for recorded verification scripts.
ingest_stage_c_runs = ingest_navigation_runs
