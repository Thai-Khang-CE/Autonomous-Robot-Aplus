from __future__ import annotations
import csv, hashlib, json, math, os, platform, re, subprocess, sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any
import yaml

METHODS = ("nav2", "ppo", "sac")
MATCHED_METHODS = ("nav2", "sac")
MATCHED_HASH = "583b12f0494bedc9919ccac16d3d0abe21c4c202bd13b4a3affee1e58f2e7e05"
POLICY_METHODS = ("ppo", "sac")
POLICY_DDS_PROFILE = "src/robot_aplus_simulation/config/supervisor_fastdds_loopback.xml"
LIFECYCLE_REQUIREMENTS = "ai/configs/navigation_benchmark/nav2_runtime_requirements.yaml"
QUALIFIED_C2_POLICY_RUNTIME_PROFILE = {
    "command_source_deadline_ns": 140_000_000,
    "nav2_composed": True,
    "software_render_threads": 2,
    "policy_goal_approach_tolerance_m": 0.15,
    "dds_profile_sha256": "bc07a4424e3bcbf9283346e1344d8c93d40044a07d3cc86f52d206c3ff027abc",
}
CONFIGS = {
    "scenario_manifest": "ai/configs/navigation_benchmark/scenario_manifest.runtime_v4.yaml",
    "protocol": "ai/configs/navigation_benchmark/experiment_protocol.yaml",
    "policy_manifest": "ai/configs/navigation_benchmark/policy_manifest.runtime_v4.yaml",
    "runtime_contract": "ai/configs/navigation_benchmark/runtime_contract.v4.yaml",
    "nav2_params": "ai/configs/navigation_benchmark/nav2_params.runtime_v4.yaml",
    "localization_params": "ai/configs/navigation_benchmark/localization_params.runtime_v1.yaml",
    "localization_source_params": "ai/configs/navigation_benchmark/nav2_params.runtime_v4.yaml",
}
FREEZE = "ai/evidence/stage_c_runtime_freeze_20261208/freeze_verification.json"

class BenchmarkPlanError(ValueError):
    """Invalid or stale immutable Stage C benchmark plan."""

def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()

def canonical_bytes(value: Any) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()

def digest(value: Any) -> str:
    return hashlib.sha256(canonical_bytes(value)).hexdigest()

def _json(path: Path) -> dict:
    try: value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc: raise BenchmarkPlanError(f"cannot read {path}: {exc}") from exc
    if not isinstance(value, dict): raise BenchmarkPlanError(f"expected JSON object: {path}")
    return value

def _yaml(path: Path) -> dict:
    try: value = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc: raise BenchmarkPlanError(f"cannot read {path}: {exc}") from exc
    if not isinstance(value, dict): raise BenchmarkPlanError(f"expected YAML mapping: {path}")
    return value

def _repo_file(root: Path, relative: str) -> Path:
    path = (root / relative).resolve()
    if not path.is_relative_to(root.resolve()) or not path.is_file():
        raise BenchmarkPlanError(f"required file missing or outside workspace: {relative}")
    return path

def _source_identity(root: Path) -> dict:
    source_root = str((root / "ai/src").resolve())
    if source_root not in sys.path:
        sys.path.insert(0, source_root)
    try:
        from robot_aplus_rl.runtime_source_identity import capture_runtime_source_identity
        return capture_runtime_source_identity(root)
    except Exception as exc: raise BenchmarkPlanError(f"cannot capture runtime source identity: {exc}") from exc

def _check_assets(root: Path, rows: list[dict], layouts_by_id: dict[str,dict]) -> None:
    source_worlds = (root / "src/robot_aplus_simulation/worlds").resolve()
    installed_worlds = (
        root / "install/robot_aplus_simulation/share/robot_aplus_simulation/worlds"
    ).resolve()
    cache = {}
    for row in rows:
        if not isinstance(row, dict): raise BenchmarkPlanError("malformed scenario row")
        layout = layouts_by_id.get(row.get("layout_id"))
        if not isinstance(layout, dict) or layout.get("split") != row.get("split"):
            raise BenchmarkPlanError(
                f"{row.get('scenario_id')} has no layout identity for split {row.get('split')}"
            )
        for field in ("world_file","world_sha256","map_yaml","map_yaml_sha256"):
            if row.get(field)!=layout.get(field):
                raise BenchmarkPlanError(f"{row.get('scenario_id')} scenario/layout {field} mismatch")
        for ref, expected, label in (
            (row.get("world_file"),row.get("world_sha256"),"world_file"),
            (row.get("map_yaml"),row.get("map_yaml_sha256"),"map_yaml"),
            (layout.get("map_image"),layout.get("map_image_sha256"),"map_image"),
        ):
            if not isinstance(ref,str) or not isinstance(expected,str):
                raise BenchmarkPlanError(f"{row.get('scenario_id')} lacks {label} identity")
            source_path = (source_worlds / Path(ref).relative_to("worlds")).resolve()
            path = source_path
            if not path.is_file():
                path = (installed_worlds / Path(ref).relative_to("worlds")).resolve()
            asset_root = source_worlds if path.is_relative_to(source_worlds) else installed_worlds
            if not path.is_relative_to(asset_root) or not path.is_file():
                raise BenchmarkPlanError(f"{row.get('scenario_id')} asset missing or unsafe: {label}")
            actual=cache.setdefault(str(path),sha256_file(path))
            if actual!=expected:
                raise BenchmarkPlanError(f"{row.get('scenario_id')} asset hash mismatch: {label}")
        route = row.get("feasible_reference_path_m")
        if (isinstance(route, bool) or not isinstance(route, (int, float))
                or not math.isfinite(route) or route <= 0):
            raise BenchmarkPlanError(f"{row.get('scenario_id')} lacks a feasible reference route")

def _validate_split_counts(rows: list[dict], expected: dict[str, int], split_name: str) -> dict[str, int]:
    if any(not isinstance(row, dict) for row in rows):
        raise BenchmarkPlanError(f"{split_name} scenario rows are malformed")
    actual = {category: sum(row.get("category") == category for row in rows) for category in expected}
    if len(rows) != sum(expected.values()) or actual != expected:
        raise BenchmarkPlanError(f"{split_name} category counts differ: {actual}")
    return actual


def _heldout_protocol_counts(spec: dict) -> dict[str, int]:
    expected = spec.get("categories")
    total = spec.get("total_scenarios")
    if (not isinstance(expected, dict) or set(expected) != {"open", "indoor", "narrow"}
            or any(type(count) is not int or count <= 0 for count in expected.values())
            or type(total) is not int or total != sum(expected.values())):
        raise BenchmarkPlanError("held-out protocol counts are missing or inconsistent")
    return expected


def _protocol_methods(benchmark: dict) -> tuple[str, ...]:
    methods = benchmark.get("methods")
    if methods == ["Nav2", "PPO", "SAC"]:
        return METHODS
    if methods == ["Nav2", "SAC"] and benchmark.get("held_out_test_scenario_list_sha256") == MATCHED_HASH:
        return MATCHED_METHODS
    if methods == ["PPO", "SAC"]:
        return POLICY_METHODS
    raise BenchmarkPlanError("unsupported frozen benchmark method set")


def validate_matched_controller(config: dict, root: Path) -> None:
    reference = _yaml(root / CONFIGS["localization_params"])
    controller = config["controller_server"]["ros__parameters"]
    mppi = controller["FollowPath"]
    limits = {"vx_max":0.07, "vx_min":0.0, "wz_max":0.15, "ax_max":0.12, "ax_min":-0.12, "az_max":0.6}
    if (config.get("amcl") != reference["amcl"] or controller.get("controller_plugins") != ["FollowPath"]
            or mppi.get("plugin") != "nav2_mppi_controller::MPPIController"
            or any(mppi.get(k) != v for k,v in limits.items())):
        raise BenchmarkPlanError("matched study requires the common AMCL, MPPI and motion limits")


def _policy_runtime_profile(benchmark: dict) -> dict:
    if "policy_runtime_profile" not in benchmark:
        return {}
    profile = benchmark["policy_runtime_profile"]
    if (_protocol_methods(benchmark) not in (POLICY_METHODS, MATCHED_METHODS) or not isinstance(profile, dict)
            or set(profile) - {"command_source_deadline_ns"} != {
                "nav2_composed", "software_render_threads", "policy_goal_approach_tolerance_m",
                "dds_profile_sha256",
            }):
        raise BenchmarkPlanError("invalid frozen policy runtime profile fields or method scope")
    if "command_source_deadline_ns" in profile:
        deadline = profile["command_source_deadline_ns"]
        if type(deadline) is not int or not 0 < deadline < 300_000_000:
            raise BenchmarkPlanError("invalid frozen command source deadline")
    tolerance = profile["policy_goal_approach_tolerance_m"]
    threads = profile["software_render_threads"]
    dds_hash = profile["dds_profile_sha256"]
    if not isinstance(dds_hash, str) or re.fullmatch(r"[0-9a-f]{64}", dds_hash) is None:
        raise BenchmarkPlanError("invalid frozen Fast DDS XML hash")
    if (type(profile["nav2_composed"]) is not bool or type(threads) is not int
            or threads not in (0, 2)
            or type(tolerance) not in (int, float) or not 0 < tolerance < 0.25):
        raise BenchmarkPlanError("invalid frozen policy runtime profile values")
    return profile


def validate_policy_runtime_profile(
    plan: dict, method: str, observed: dict, *, include_dds: bool = True,
) -> None:
    profile = plan.get("policy_runtime_profile", {})
    if method == "nav2" and plan.get("methods") == list(MATCHED_METHODS):
        profile = {k:v for k,v in profile.items() if k != "policy_goal_approach_tolerance_m"}
    elif method not in POLICY_METHODS:
        return
    if any(type(observed.get(key)) is not type(value) or observed[key] != value
           for key, value in profile.items()
           if include_dds or key != "dds_profile_sha256"):
        raise BenchmarkPlanError("policy runtime settings differ from the frozen profile")


def _schedule_namespace(identity: str, methods: tuple[str, ...]) -> str:
    return identity if methods == METHODS else digest({"namespace": identity, "methods": methods})


def _validate_schedule_pairs(
    entries: list[dict], scenarios: list[dict], *, methods: tuple[str, ...] = METHODS,
) -> None:
    expected = {(scenario["scenario_id"], method) for scenario in scenarios for method in methods}
    pairs = {(entry["scenario_id"], entry["method"]) for entry in entries}
    if (len(expected) != len(scenarios) * len(methods) or len(entries) != len(expected)
            or len({entry["entry_id"] for entry in entries}) != len(expected) or pairs != expected):
        raise BenchmarkPlanError("schedule does not contain one unique entry per scenario and method")


def _validate_freeze_routes(routes: list[dict], manifest_rows: list[dict]) -> None:
    expected = {
        row["scenario_id"]: row.get("feasible_reference_path_m")
        for row in manifest_rows
        if isinstance(row, dict) and isinstance(row.get("scenario_id"), str)
    }
    if len(expected) != len(manifest_rows) or len(routes) != len(expected):
        raise BenchmarkPlanError("runtime refreeze route count or scenario identity is incomplete")
    observed = {}
    for route in routes:
        if not isinstance(route, dict) or route.get("result") != "PASS":
            raise BenchmarkPlanError("runtime refreeze contains a non-PASS route verification")
        scenario_id = route.get("scenario_id")
        if not isinstance(scenario_id, str) or scenario_id in observed:
            raise BenchmarkPlanError("runtime refreeze route identity or length is malformed")
        if "reference_path_m" in route and not (
            "old_grid_reference_m" in route or "new_grid_reference_m" in route
        ):
            route_lengths = (route["reference_path_m"],)
        elif ("reference_path_m" not in route
                and "old_grid_reference_m" in route
                and "new_grid_reference_m" in route):
            # v4 freezes recorded both values; require each to match the manifest.
            route_lengths = (route["old_grid_reference_m"], route["new_grid_reference_m"])
        else:
            raise BenchmarkPlanError("runtime refreeze route identity or length is malformed")
        if any(
            isinstance(length, bool) or not isinstance(length, (int, float))
            or not math.isfinite(length) or length <= 0
            for length in route_lengths
        ):
            raise BenchmarkPlanError("runtime refreeze route identity or length is malformed")
        observed[scenario_id] = tuple(float(length) for length in route_lengths)
    if set(observed) != set(expected):
        raise BenchmarkPlanError("runtime refreeze route IDs do not match the scenario manifest")
    for scenario_id, expected_length in expected.items():
        if (isinstance(expected_length, bool) or not isinstance(expected_length, (int, float))
                or not math.isfinite(expected_length)
                or expected_length <= 0
                or any(length != float(expected_length) for length in observed[scenario_id])):
            raise BenchmarkPlanError(
                f"runtime refreeze reference length differs for {scenario_id}"
            )


def _check_freeze(
    root: Path, manifest_sha: str, manifest_rows: list[dict],
    freeze_verification_path: str | Path | None = None,
) -> tuple[Path,dict]:
    relative = freeze_verification_path or FREEZE
    path = _repo_file(root, str(relative))
    freeze = _json(path)
    routes = freeze.get("routes")
    if (freeze.get("result") != "PASS" or freeze.get("manifest_sha256") != manifest_sha
        or freeze.get("scenario_count") != len(manifest_rows) or freeze.get("world_count") != 39
        or freeze.get("unchanged_scenario_identity") is not True or freeze.get("reference_lengths_changed") != 0
        or not isinstance(routes, list)):
        raise BenchmarkPlanError("runtime refreeze verification is missing, stale, or incomplete")
    _validate_freeze_routes(routes, manifest_rows)
    return path, freeze


def _policy_worker_timers_match_contract(worker_source: str) -> bool:
    """Check both immediate and deferred policy timers against the same steady-time period."""
    timer_patterns = (
        r"self\._timer\s*=\s*self\.create_timer\(\s*config\.dt,\s*self\._tick,\s*clock=Clock\(clock_type=ClockType\.STEADY_TIME\)\s*\)",
        r"self\._timer\s*=\s*self\.create_timer\(\s*self\._config_dt,\s*self\._tick,\s*clock=Clock\(clock_type=ClockType\.STEADY_TIME\)\s*\)",
    )
    period_is_bound = re.search(r"self\._config_dt\s*=\s*config\.dt", worker_source) is not None
    timers_are_steady = all(re.search(pattern, worker_source) is not None for pattern in timer_patterns)
    return period_is_bound and timers_are_steady


def _verify_policy_runtime_semantics(root: Path, policies: dict, protocol: dict, contract: dict) -> None:
    """Reject policy metadata that disagrees with the implementation and working protocol."""
    from robot_aplus_rl.scan_observation import ANGLE_TIE_TOLERANCE_RAD, RAY_SELECTION_RULE

    observation = policies.get("observation_contract", {})
    timing = policies.get("timing", {})
    contract_policy = contract.get("policy", {})
    contract_observation = contract_policy.get("observation_contract", {})
    contract_timing = contract_policy.get("timing", {})
    if observation.get("ray_selection_rule") != RAY_SELECTION_RULE:
        raise BenchmarkPlanError("policy observation ray-selection metadata differs from runtime")
    if observation.get("angular_tie_tolerance_rad") != ANGLE_TIE_TOLERANCE_RAD:
        raise BenchmarkPlanError("policy observation tie tolerance differs from runtime")
    if observation.get("angular_tie_range_reducer") != "minimum":
        raise BenchmarkPlanError("policy observation tie reducer differs from runtime")
    if "minimum-sector" in str(observation.get("ranges", "")).lower():
        raise BenchmarkPlanError("wide-sector minimum metadata is incompatible with nearest-ray runtime")
    if (observation.get("range_normalization")
            != "clip to [0, 3.5 m], then divide by 3.5 m"):
        raise BenchmarkPlanError("policy range-normalization metadata differs from runtime")
    if (timing.get("policy_worker_period_s") != 0.2
            or timing.get("policy_worker_clock") != "ROS STEADY_TIME"
            or timing.get("supervisor_period_s") != 0.05):
        raise BenchmarkPlanError("policy timer metadata does not match the qualified runtime contract")
    if "protocol_period_metadata_correction_required" in timing:
        raise BenchmarkPlanError("policy manifest retains a stale protocol-period correction flag")
    if contract_observation != {
        "dimension": observation.get("dimension"),
        "ray_selection_rule": RAY_SELECTION_RULE,
        "angular_tie_tolerance_rad": ANGLE_TIE_TOLERANCE_RAD,
        "angular_tie_range_reducer": "minimum",
        "range_normalization": "clip to [0, 3.5 m], then divide by 3.5 m",
    }:
        raise BenchmarkPlanError("runtime contract observation semantics differ from policy manifest")
    expected_timing = {
        "policy_worker_period_s": 0.2,
        "policy_worker_clock": "ROS STEADY_TIME",
        "supervisor_period_s": 0.05,
        "lidar_rate_sim_hz": 30,
    }
    if contract_timing != expected_timing:
        raise BenchmarkPlanError("runtime contract timer semantics differ from the implementation")
    environment = _yaml(root / "ai/configs/environment.yaml")
    worker_period = environment.get("task", {}).get("dt")
    if worker_period != timing.get("policy_worker_period_s"):
        raise BenchmarkPlanError("policy worker period differs from the numerical environment dt")
    worker_source = (root / "ai/src/robot_aplus_rl/ros_policy_worker.py").read_text(encoding="utf-8")
    if not _policy_worker_timers_match_contract(worker_source):
        raise BenchmarkPlanError(
            "policy worker timer implementation differs from the declared STEADY_TIME contract"
        )
    supervisor_source = (root / "ai/src/robot_aplus_rl/ros_command_supervisor.py").read_text(encoding="utf-8")
    match = re.search(r"^WATCHDOG_PERIOD\s*=\s*([0-9.]+)\s*$", supervisor_source, re.MULTILINE)
    if match is None or float(match.group(1)) != timing.get("supervisor_period_s"):
        raise BenchmarkPlanError("supervisor timer implementation differs from its declared period")
    protocol_period = protocol.get("simulation_sensor_timing", {}).get("policy_inference_period_s")
    if protocol_period != worker_period:
        raise BenchmarkPlanError("working protocol policy period differs from the actual worker timer")
    lidar_rate = protocol.get("simulation_sensor_timing", {}).get("qualification_lidar_update_rate_hz")
    if lidar_rate != timing.get("lidar_rate_sim_hz"):
        raise BenchmarkPlanError("policy and protocol LiDAR rates differ")


def require_gazebo_motion_authorization(protocol: dict, plan: dict | None = None) -> None:
    authorization = protocol.get("motion_authorization")
    if (
        protocol.get("protocol_status") != "user_authorized_working_protocol"
        or not isinstance(authorization, dict)
        or authorization.get("granted_by_user") is not True
        or authorization.get("physical_hardware") is not False
    ):
        raise BenchmarkPlanError("working protocol does not record Gazebo-only user authorization")
    if plan is not None and (
        plan.get("protocol_status") != protocol["protocol_status"]
        or digest(plan.get("motion_authorization")) != digest(authorization)
    ):
        raise BenchmarkPlanError("plan motion authorization differs from the frozen protocol")


def require_frozen_motion_authorization(plan: dict) -> None:
    """Check the referenced protocol bytes independently of the plan's status field."""
    protocol_path = plan.get("config_paths", {}).get("protocol")
    expected_hash = plan.get("config_sha256", {}).get("protocol")
    if not isinstance(protocol_path, str) or not protocol_path or not isinstance(expected_hash, str):
        raise BenchmarkPlanError("held-out motion requires a hash-pinned protocol")
    path = Path(protocol_path)
    try:
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != expected_hash:
            raise BenchmarkPlanError("frozen config changed: protocol")
        protocol = yaml.safe_load(data)
    except (OSError, yaml.YAMLError) as exc:
        raise BenchmarkPlanError(f"cannot read frozen motion protocol: {exc}") from exc
    if not isinstance(protocol, dict):
        raise BenchmarkPlanError("frozen motion protocol must be a mapping")
    require_gazebo_motion_authorization(protocol, plan)


def frozen_lifecycle_requirements(plan: dict, root: Path) -> Path:
    """Resolve the lifecycle requirements used by new plans and legacy callers."""
    recorded_path = plan.get("config_paths", {}).get("lifecycle_requirements")
    if recorded_path is None and not plan.get("policy_runtime_profile"):
        return root / LIFECYCLE_REQUIREMENTS
    path = _repo_file(root, LIFECYCLE_REQUIREMENTS)
    expected_hash = plan.get("config_sha256", {}).get("lifecycle_requirements")
    if recorded_path != str(path) or sha256_file(path) != expected_hash:
        raise BenchmarkPlanError("lifecycle requirements differ from the frozen plan")
    return path


def _verify_config(
    root: Path, plugin_path: Path, *, config_paths: dict[str,str] | None = None,
    freeze_verification_path: str | Path | None = None,
) -> dict:
    selected = dict(CONFIGS)
    if config_paths is not None:
        unknown = set(config_paths) - set(CONFIGS)
        if unknown:
            raise BenchmarkPlanError(f"unsupported benchmark config keys: {sorted(unknown)}")
        selected.update(config_paths)
    required = ("protocol", "scenario_manifest", "policy_manifest", "runtime_contract")
    if any(not isinstance(selected.get(key), str) or not selected[key] for key in required):
        raise BenchmarkPlanError("protocol, manifest, policy manifest and runtime contract are required")
    paths = {key: _repo_file(root, selected[key]) for key in required}
    protocol = _yaml(paths["protocol"])
    bench = protocol.get("benchmark", {})
    methods = _protocol_methods(bench)
    if methods in (METHODS, MATCHED_METHODS):
        nav2_ref = bench.get("nav2_params") or bench.get("nav2_params_candidate")
        if not isinstance(nav2_ref, str) or nav2_ref != selected.get("nav2_params"):
            raise BenchmarkPlanError("common Nav2/PPO/SAC protocols must pin their Nav2 parameter file")
        paths["nav2_params"] = _repo_file(root, nav2_ref)
    else:
        if bench.get("nav2_params") or bench.get("nav2_params_candidate"):
            raise BenchmarkPlanError("PPO/SAC-only protocol must not depend on Nav2 planner/controller parameters")
        localization_ref = bench.get("localization_params")
        if (not isinstance(localization_ref, str)
                or localization_ref != selected.get("localization_params")):
            raise BenchmarkPlanError("PPO/SAC-only protocol must pin its AMCL localization parameters")
        paths["localization_params"] = _repo_file(root, localization_ref)
        if bench.get("localization_params_sha256") != sha256_file(paths["localization_params"]):
            raise BenchmarkPlanError("PPO/SAC localization parameter hash differs from the protocol")
        provenance = bench.get("localization_profile_provenance")
        source_ref = provenance.get("source_config") if isinstance(provenance, dict) else None
        if (not isinstance(source_ref, str)
                or source_ref != selected.get("localization_source_params")):
            raise BenchmarkPlanError("PPO/SAC localization profile lacks its C1 source configuration")
        paths["localization_source_params"] = _repo_file(root, source_ref)
        if provenance.get("source_config_sha256") != sha256_file(paths["localization_source_params"]):
            raise BenchmarkPlanError("C1 localization source configuration hash differs from the protocol")
        if provenance.get("projected_sections") != ["amcl"]:
            raise BenchmarkPlanError("PPO/SAC localization projection must contain AMCL only")
    configs = {key: _yaml(path) for key, path in paths.items()}
    if methods == POLICY_METHODS:
        if (not isinstance(configs["localization_params"], dict)
                or set(configs["localization_params"]) != {"amcl"}):
            raise BenchmarkPlanError("PPO/SAC localization profile must contain AMCL parameters only")
        if configs["localization_params"] != {"amcl": configs["localization_source_params"].get("amcl")}:
            raise BenchmarkPlanError("AMCL-only profile differs from the C1-qualified AMCL parameters")
    manifest = configs["scenario_manifest"]
    policies = configs["policy_manifest"]
    contract = configs["runtime_contract"]
    _verify_policy_runtime_semantics(root, policies, protocol, contract)
    profile = _policy_runtime_profile(bench)
    if methods == MATCHED_METHODS:
        validate_matched_controller(configs["nav2_params"], root)
    if methods in (POLICY_METHODS, MATCHED_METHODS) and profile != QUALIFIED_C2_POLICY_RUNTIME_PROFILE:
        raise BenchmarkPlanError("PPO/SAC protocol must bind the exact C1-qualified runtime profile")
    if profile and sha256_file(_repo_file(root, POLICY_DDS_PROFILE)) != profile["dds_profile_sha256"]:
        raise BenchmarkPlanError("frozen Fast DDS profile differs from the repository XML")
    require_gazebo_motion_authorization(protocol)
    paths["lifecycle_requirements"] = _repo_file(root, LIFECYCLE_REQUIREMENTS)
    if protocol.get("official_capstone_acceptance_specification") != "unverified":
        raise BenchmarkPlanError("official acceptance-specification status changed unexpectedly")
    for key in ("scenario_manifest", "policy_manifest", "runtime_contract"):
        if bench.get(key) != selected[key]:
            raise BenchmarkPlanError(f"protocol {key} reference mismatch")
    manifest_path=paths["scenario_manifest"]; manifest_sha=sha256_file(manifest_path)
    if bench.get("scenario_manifest_sha256") != manifest_sha: raise BenchmarkPlanError("manifest SHA does not match protocol")
    manifest_protocol = manifest.get("protocol")
    manifest_protocol_matches = manifest_protocol == selected["protocol"]
    if not manifest_protocol_matches and methods == POLICY_METHODS:
        source_protocol = bench.get("scenario_manifest_source_protocol")
        source_protocol_sha = bench.get("scenario_manifest_source_protocol_sha256")
        if (source_protocol == manifest_protocol and isinstance(source_protocol, str)
                and source_protocol_sha == sha256_file(_repo_file(root, source_protocol))):
            manifest_protocol_matches = True
    if (not manifest_protocol_matches
            or manifest.get("runtime_contract") != selected["runtime_contract"]):
        raise BenchmarkPlanError("manifest protocol provenance or runtime contract differs from the frozen protocol")
    rows=manifest.get("scenarios")
    if not isinstance(rows,list) or not rows: raise BenchmarkPlanError("scenario list missing")
    ids=[r.get("scenario_id") for r in rows if isinstance(r,dict)]
    if len(ids)!=len(rows) or len(ids)!=len(set(ids)): raise BenchmarkPlanError("malformed or duplicate scenario IDs")
    held=[r for r in rows if r.get("split")=="held_out_test"]
    validation=[r for r in rows if r.get("split")=="validation"]
    spec=bench.get("held_out_test",{})
    if len(held) + len(validation) != len(rows):
        raise BenchmarkPlanError("scenario manifest contains an unsupported split")
    expected = _heldout_protocol_counts(spec)
    actual = _validate_split_counts(held, expected, "held-out")
    validation_spec=bench.get("validation",{})
    expected_validation={"open":30,"indoor":30,"narrow":30}
    _validate_split_counts(validation, expected_validation, "validation")
    if (validation_spec.get("total_scenarios")!=90
            or validation_spec.get("categories")!=expected_validation):
        raise BenchmarkPlanError(f"validation protocol counts differ: {validation_spec}")
    methods = _protocol_methods(bench)
    if spec.get("same_scenario_ids_for_all_methods") is not True:
        raise BenchmarkPlanError("method pairing contract is not frozen")
    held_hash=digest(held)
    if bench.get("held_out_test_scenario_list_sha256")!=held_hash: raise BenchmarkPlanError("held-out canonical scenario-list hash mismatch")
    diversity=spec.get("unique_world_layouts_by_category",{})
    world_sets={c:set() for c in expected}; layout_sets={c:set() for c in expected}
    for row in held:
        c=row.get("category")
        if c not in world_sets: raise BenchmarkPlanError(f"unknown held-out category: {c}")
        world_sets[c].add(row.get("world_sha256")); layout_sets[c].add(row.get("layout_id"))
    if any(len(world_sets[c])!=diversity.get(c) or len(layout_sets[c])!=diversity.get(c) for c in expected):
        raise BenchmarkPlanError("held-out world/layout diversity differs from protocol")
    if len(set.union(*world_sets.values())) != (26 if methods == MATCHED_METHODS else 30): raise BenchmarkPlanError("expected exactly 30 unique held-out worlds")
    layout_rows=manifest.get("layouts")
    if not isinstance(layout_rows,list):
        raise BenchmarkPlanError("manifest lacks layout-level world/map asset hashes")
    layouts_by_id={row.get("layout_id"):row for row in layout_rows if isinstance(row,dict)}
    if len(layouts_by_id)!=len(layout_rows):
        raise BenchmarkPlanError("manifest layouts are malformed or duplicated")
    _check_assets(root, rows, layouts_by_id)
    freeze_path,freeze=_check_freeze(
        root, manifest_sha, rows, freeze_verification_path=freeze_verification_path,
    )
    caps=bench.get("common_evaluation_caps",{})
    p_caps=policies.get("action_contract",{})
    r_caps=contract.get("action",{}).get("currently_qualified_policy_caps",{})
    expected_caps={"linear_mps":0.07,"angular_radps":0.15}
    if ({"linear_mps":caps.get("linear_mps"),"angular_radps":caps.get("angular_radps")}!=expected_caps
            or {"linear_mps":r_caps.get("linear_mps"),"angular_radps":r_caps.get("angular_radps")}!=expected_caps
            or {"linear_mps":p_caps.get("deployment_linear_max_mps"),"angular_radps":p_caps.get("deployment_angular_max_radps")}!=expected_caps):
        raise BenchmarkPlanError("policy/runtime/protocol qualified caps differ from 0.07/0.15")
    if policies.get("observation_contract",{}).get("dimension")!=11 or policies.get("inference_mode")!="deterministic CPU":
        raise BenchmarkPlanError("policy contract is not frozen 11D deterministic CPU")
    rate=contract.get("sensors",{}).get("rate_sim_hz")
    if rate!=30 or rate!=policies.get("timing",{}).get("lidar_rate_sim_hz") or rate!=protocol.get("simulation_sensor_timing",{}).get("qualification_lidar_update_rate_hz"):
        raise BenchmarkPlanError("runtime/policy/protocol LiDAR rate mismatch")
    safety=contract.get("safety",{}); protocol_safety=protocol.get("safety",{})
    if safety.get("watchdog_wall_s")!=0.3 or protocol_safety.get("maximum_simulator_stall_wall_s")!=0.3:
        raise BenchmarkPlanError("watchdog/simulator-stall threshold changed from 300 ms")
    if safety.get("stop_acceptance_wall_s")!=0.85 or protocol_safety.get("emergency_stop_acceptance_wall_s")!=0.85:
        raise BenchmarkPlanError("emergency-stop criterion changed from 0.85 s")
    checkpoints={}
    for item in policies.get("checkpoints",[]):
        algorithm=str(item.get("algorithm","")).lower()
        path=Path(item.get("path","")).resolve()
        if algorithm not in ("ppo","sac") or algorithm in checkpoints or not path.is_file() or sha256_file(path)!=item.get("sha256"):
            raise BenchmarkPlanError(f"checkpoint identity invalid: {algorithm}")
        checkpoints[algorithm]={"path":str(path),"sha256":item["sha256"],"training_seed":item.get("training_seed")}
    if set(checkpoints) != ({"sac"} if methods == MATCHED_METHODS else {"ppo","sac"}): raise BenchmarkPlanError("exactly one PPO and SAC checkpoint are required")
    plugin=plugin_path.resolve()
    if not plugin.is_file(): raise BenchmarkPlanError(f"watchdog plugin missing: {plugin}")
    hashes={k:sha256_file(v) for k,v in paths.items()}
    hashes["watchdog_plugin"]=sha256_file(plugin); hashes["freeze_verification"]=sha256_file(freeze_path)
    resolved={k:str(v) for k,v in paths.items()}
    return {"manifest":manifest,"protocol":protocol,"policies":policies,"contract":contract,"held":held,
        "validation_count":len(validation),"methods":methods,"policy_runtime_profile":profile,"category_counts":actual,"world_counts":{c:len(world_sets[c]) for c in expected},
        "paths":resolved,"hashes":hashes,"checkpoints":checkpoints,"plugin":str(plugin),
        "source_identity":_source_identity(root),"freeze_path":str(freeze_path),"freeze":freeze}

def verify_supersedable_prelaunch_import_failure(launcher_log_path: Path, workspace_root: Path) -> dict:
    """Verify a failed entry stopped at a known module import before any simulator startup."""
    root = workspace_root.resolve()
    log_path = launcher_log_path.resolve()
    evidence_root = (root / "ai/evidence").resolve()
    if (not log_path.is_relative_to(evidence_root)
            or log_path.parent.name != "launcher_logs"
            or log_path.suffix != ".log"):
        raise BenchmarkPlanError("superseded launcher failure must be a launcher log under ai/evidence")
    plan_dir = log_path.parent.parent.resolve()
    prior_plan_path = plan_dir / "benchmark_plan.json"
    prior_plan = load_benchmark_plan(prior_plan_path)
    entry_id = log_path.stem
    entry = get_plan_entry(prior_plan, entry_id)
    method = entry.get("method")
    if method not in {"nav2", "ppo", "sac"}:
        raise BenchmarkPlanError("known import failure supersession requires a frozen navigation method")
    if method != "nav2" and entry.get("split") != "held_out_test":
        raise BenchmarkPlanError("policy import failure supersession is restricted to held-out PPO/SAC")

    import_statement = "from gz.msgs10.boolean_pb2 import Boolean as GazeboBoolean"
    source_path = root / "ai/scripts/verify_navigation_safety.py"
    if not source_path.is_file():
        raise BenchmarkPlanError("prearm source for launcher failure is missing")
    source_text = source_path.read_text(encoding="utf-8")
    source_lines = source_text.splitlines()
    matching_lines = [index + 1 for index, line in enumerate(source_lines)
                      if line.strip() == import_statement]
    main_guard = source_text.find("if __name__ == ")
    if len(matching_lines) != 1 or main_guard < 0:
        raise BenchmarkPlanError("prearm source no longer proves the failed import precedes execution")
    import_line = matching_lines[0]
    if source_text.find(import_statement) > main_guard:
        raise BenchmarkPlanError("failed import is not before the prearm entry point")
    source_sha = sha256_file(source_path)
    frozen_source = {
        row.get("path"): row.get("sha256")
        for row in prior_plan.get("source_identity", {}).get("source_files", [])
    }
    source_relative = source_path.relative_to(root).as_posix()
    if frozen_source.get(source_relative) != source_sha:
        raise BenchmarkPlanError("prearm source differs from the source frozen for the failed attempt")

    log_text = log_path.read_text(encoding="utf-8")
    frame = f'File "{source_path}", line {import_line}, in <module>'
    if (frame not in log_text or import_statement not in log_text
            or "ModuleNotFoundError: No module named 'gz'" not in log_text):
        raise BenchmarkPlanError("launcher log does not prove the known Gazebo Python import failure")

    run_dir = plan_dir / "attempts" / entry_id
    if run_dir.exists() and any(run_dir.iterdir()):
        raise BenchmarkPlanError("prelaunch failure directory contains runtime evidence and cannot be superseded")
    if (run_dir / "result.json").exists():
        raise BenchmarkPlanError("launcher failure unexpectedly has a result.json")
    ledger_path = plan_dir / "attempts.jsonl"
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger
    ledger = read_attempt_ledger(ledger_path, prior_plan["plan_sha256"])
    state = ledger["states"].get(entry_id)
    if (not state or not state.get("started") or not state.get("finished")
            or state.get("adopted")):
        raise BenchmarkPlanError("launcher failure is not a complete single attempt in its frozen ledger")
    command = state["start"].get("payload", {}).get("command", [])
    if not isinstance(command, list):
        raise BenchmarkPlanError("failed launcher command is malformed")
    expected_output = str(run_dir.resolve())
    try:
        script_index = command.index(str(source_path))
        output_index = command.index("--output")
        entry_index = command.index("--benchmark-entry-id")
        plan_index = command.index("--benchmark-plan")
        scenario_index = command.index("--scenario-id")
        method_flag = "--navigation-method" if method == "nav2" else "--algorithm"
        method_index = command.index(method_flag)
    except ValueError as exc:
        raise BenchmarkPlanError("failed launcher command does not identify its prearm inputs") from exc
    if (script_index < 1 or command[output_index + 1] != expected_output
            or command[entry_index + 1] != entry_id
            or command[plan_index + 1] != str(prior_plan_path.resolve())
            or command[scenario_index + 1] != entry["scenario_id"]
            or command[method_index + 1] != method):
        raise BenchmarkPlanError("failed launcher command differs from the recorded frozen entry")
    if method != "nav2":
        checkpoint = prior_plan.get("checkpoints", {}).get(method, {})
        try:
            checkpoint_index = command.index("--checkpoint")
            checkpoint_hash_index = command.index("--expected-sha256")
        except ValueError as exc:
            raise BenchmarkPlanError("failed policy command omits its frozen checkpoint identity") from exc
        if (command[checkpoint_index + 1] != checkpoint.get("path")
                or command[checkpoint_hash_index + 1] != entry.get("checkpoint_sha256")
                or checkpoint.get("sha256") != entry.get("checkpoint_sha256")):
            raise BenchmarkPlanError("failed policy command differs from the frozen checkpoint identity")
    finish = state["finish"].get("payload", {})
    if (finish.get("result_status") != "FAIL"
            or finish.get("reason") != "runner_exit_1"
            or finish.get("runner_returncode") != 1
            or finish.get("timed_out") is not False
            or finish.get("outcome") is not None
            or finish.get("watchdog_expirations") is not None
            or finish.get("result_json_sha256") is not None
            or not isinstance(finish.get("elapsed_wall_s"), (int, float))
            or finish["elapsed_wall_s"] > 5.0):
        raise BenchmarkPlanError("ledger does not prove a short pre-simulator launcher import failure")
    try:
        relative_log = log_path.relative_to(root).as_posix()
        relative_plan = prior_plan_path.relative_to(root).as_posix()
        relative_ledger = ledger_path.relative_to(root).as_posix()
    except ValueError as exc:
        raise BenchmarkPlanError("launcher failure references paths outside the workspace") from exc
    return {
        "failure_kind": "prelaunch_import_failure",
        "launcher_log_path": relative_log,
        "launcher_log_sha256": sha256_file(log_path),
        "attempts_path": relative_ledger,
        "attempts_sha256": sha256_file(ledger_path),
        "prior_plan_path": relative_plan,
        "prior_plan_sha256": prior_plan["plan_sha256"],
        "entry_id": entry_id,
        "scenario_id": entry["scenario_id"],
        "method": entry["method"],
        "classification": "prelaunch_environment_import_failure_no_sim_no_arm_no_motion",
        "import_error": "ModuleNotFoundError: No module named 'gz'",
        "import_source_path": source_relative,
        "import_source_sha256": source_sha,
        "import_source_line": import_line,
        "attempt_start_event_sha256": state["start"]["event_sha256"],
        "attempt_finish_event_sha256": state["finish"]["event_sha256"],
    }



def verify_supersedable_policy_prelaunch_import_failure(
    launcher_log_path: Path, workspace_root: Path
) -> dict:
    """Verify a PPO/SAC launch stopped at the repository import before execution."""
    root = workspace_root.resolve()
    log_path = launcher_log_path.resolve()
    evidence_root = (root / "ai/evidence").resolve()
    if (not log_path.is_relative_to(evidence_root)
            or log_path.parent.name != "launcher_logs"
            or log_path.suffix != ".log"):
        raise BenchmarkPlanError("superseded launcher failure must be a launcher log under ai/evidence")
    plan_dir = log_path.parent.parent.resolve()
    prior_plan_path = plan_dir / "benchmark_plan.json"
    prior_plan = load_benchmark_plan(prior_plan_path)
    entry_id = log_path.stem
    entry = get_plan_entry(prior_plan, entry_id)
    if entry.get("method") not in {"ppo", "sac"} or entry.get("split") != "held_out_test":
        raise BenchmarkPlanError("repository-package import supersession is restricted to held-out PPO/SAC")

    source_path = root / "ai/scripts/verify_navigation_safety.py"
    import_statement = "from robot_aplus_rl.command_owner_identity import ("
    source_text = source_path.read_text(encoding="utf-8")
    matching_lines = [index + 1 for index, line in enumerate(source_text.splitlines())
                      if line.strip() == import_statement]
    main_guard = source_text.find("if __name__ == ")
    if len(matching_lines) != 1 or main_guard < 0:
        raise BenchmarkPlanError("prearm source no longer proves the repository import precedes execution")
    import_line = matching_lines[0]
    if source_text.find(import_statement) > main_guard:
        raise BenchmarkPlanError("failed repository import is not before the prearm entry point")
    source_sha = sha256_file(source_path)
    frozen_sources = {
        row.get("path"): row.get("sha256")
        for row in prior_plan.get("source_identity", {}).get("source_files", [])
    }
    source_relative = source_path.relative_to(root).as_posix()
    if frozen_sources.get(source_relative) != source_sha:
        raise BenchmarkPlanError("prearm source differs from the source frozen for the failed attempt")

    import_error = "ModuleNotFoundError: No module named 'robot_aplus_rl'"
    log_text = log_path.read_text(encoding="utf-8")
    frame = f'File "{source_path}", line {import_line}, in <module>'
    if frame not in log_text or import_statement not in log_text or import_error not in log_text:
        raise BenchmarkPlanError("launcher log does not prove the exact repository-package import failure")

    run_dir = plan_dir / "attempts" / entry_id
    if run_dir.exists() and any(run_dir.iterdir()):
        raise BenchmarkPlanError("prelaunch failure directory contains runtime evidence and cannot be superseded")
    if (run_dir / "result.json").exists():
        raise BenchmarkPlanError("launcher failure unexpectedly has a result.json")
    ledger_path = plan_dir / "attempts.jsonl"
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger
    ledger = read_attempt_ledger(ledger_path, prior_plan["plan_sha256"])
    state = ledger["states"].get(entry_id)
    if not state or not state.get("started") or not state.get("finished") or state.get("adopted"):
        raise BenchmarkPlanError("policy import failure is not a complete non-adopted ledger attempt")
    command = state["start"].get("payload", {}).get("command", [])
    if not isinstance(command, list):
        raise BenchmarkPlanError("failed policy launcher command is malformed")
    expected_values = {
        "--output": str(run_dir.resolve()),
        "--benchmark-plan": str(prior_plan_path.resolve()),
        "--benchmark-entry-id": entry_id,
        "--algorithm": entry["method"],
    }
    try:
        script_index = command.index(str(source_path))
        for option, expected in expected_values.items():
            if command[command.index(option) + 1] != expected:
                raise BenchmarkPlanError("failed launcher command differs from the frozen policy entry")
    except (ValueError, IndexError) as exc:
        raise BenchmarkPlanError("failed launcher command does not identify the frozen policy inputs") from exc
    if script_index != 1 or "--navigation-method" in command:
        raise BenchmarkPlanError("failed launcher command does not match the policy execution path")

    finish = state["finish"].get("payload", {})
    if (finish.get("result_status") != "FAIL"
            or finish.get("reason") != "runner_exit_1"
            or finish.get("runner_returncode") != 1
            or finish.get("timed_out") is not False
            or finish.get("outcome") is not None
            or finish.get("watchdog_expirations") is not None
            or finish.get("result_json_sha256") is not None
            or not isinstance(finish.get("elapsed_wall_s"), (int, float))
            or finish["elapsed_wall_s"] > 5.0):
        raise BenchmarkPlanError("ledger does not prove a short pre-simulator policy import failure")
    return {
        "failure_kind": "prelaunch_policy_import_failure",
        "launcher_log_path": log_path.relative_to(root).as_posix(),
        "launcher_log_sha256": sha256_file(log_path),
        "attempts_path": ledger_path.relative_to(root).as_posix(),
        "attempts_sha256": sha256_file(ledger_path),
        "prior_plan_path": prior_plan_path.relative_to(root).as_posix(),
        "prior_plan_sha256": prior_plan["plan_sha256"],
        "entry_id": entry_id,
        "scenario_id": entry["scenario_id"],
        "method": entry["method"],
        "classification": "prelaunch_environment_import_failure_no_sim_no_arm_no_motion",
        "import_error": import_error,
        "import_source_path": source_relative,
        "import_source_sha256": source_sha,
        "import_source_line": import_line,
        "attempt_start_event_sha256": state["start"]["event_sha256"],
        "attempt_finish_event_sha256": state["finish"]["event_sha256"],
    }


def verify_supersedable_stamped_bridge_prelaunch_failure(
    launcher_log_path: Path, workspace_root: Path
) -> dict:
    """Verify the frozen policy launcher stopped on a stale installed bridge config."""
    root = workspace_root.resolve()
    log_path = launcher_log_path.resolve()
    evidence_root = (root / "ai/evidence").resolve()
    if (not log_path.is_relative_to(evidence_root)
            or log_path.parent.name != "launcher_logs"
            or log_path.suffix != ".log"):
        raise BenchmarkPlanError("superseded launcher failure must be a launcher log under ai/evidence")
    plan_dir = log_path.parent.parent.resolve()
    prior_plan_path = plan_dir / "benchmark_plan.json"
    prior_plan = load_benchmark_plan(prior_plan_path)
    entry_id = log_path.stem
    entry = get_plan_entry(prior_plan, entry_id)
    if entry.get("method") not in {"ppo", "sac"} or entry.get("split") != "held_out_test":
        raise BenchmarkPlanError("stamped-bridge prelaunch supersession is restricted to held-out PPO/SAC")

    source_path = root / "ai/scripts/verify_navigation_safety.py"
    source_text = source_path.read_text(encoding="utf-8")
    call = '"sha256": verify_stamped_command_bridge(share, REPOSITORY_ROOT),'
    guard = 'raise ValueError("installed stamped command bridge differs from the source configuration")'
    call_offsets = [m.start() for m in re.finditer(re.escape(call), source_text)]
    guard_offsets = [m.start() for m in re.finditer(re.escape(guard), source_text)]
    launch_marker = 'command = [\n        "ros2", "launch", "robot_aplus_simulation",'
    launch_offset = source_text.find(launch_marker)
    run_offset = source_text.find("def run(")
    if (len(call_offsets) != 1 or len(guard_offsets) != 1 or run_offset < 0
            or launch_offset < 0 or not run_offset < call_offsets[0] < launch_offset):
        raise BenchmarkPlanError("prearm source no longer proves bridge validation precedes simulator launch")

    source_sha = sha256_file(source_path)
    bridge_config = root / "src/robot_aplus_simulation/config/bridge_policy_stamped_command.yaml"
    if not bridge_config.is_file():
        raise BenchmarkPlanError("frozen stamped bridge source configuration is missing")
    bridge_sha = sha256_file(bridge_config)
    frozen_sources = {
        row.get("path"): row.get("sha256")
        for row in prior_plan.get("source_identity", {}).get("source_files", [])
    }
    source_relative = source_path.relative_to(root).as_posix()
    bridge_relative = bridge_config.relative_to(root).as_posix()
    if (frozen_sources.get(source_relative) != source_sha
            or frozen_sources.get(bridge_relative) != bridge_sha):
        raise BenchmarkPlanError("bridge prelaunch inputs differ from the source frozen for the failed attempt")

    log_text = log_path.read_text(encoding="utf-8")
    line_number = lambda offset: source_text.count("\n", 0, offset) + 1
    expected_error = "ValueError: installed stamped command bridge differs from the source configuration"
    frames = (
        f'File "{source_path}", line {line_number(call_offsets[0])}, in run',
        f'File "{source_path}", line {line_number(guard_offsets[0])}, in verify_stamped_command_bridge',
    )
    if expected_error not in log_text or any(frame not in log_text for frame in frames):
        raise BenchmarkPlanError("launcher log does not prove the exact frozen stamped-bridge mismatch")

    run_dir = plan_dir / "attempts" / entry_id
    identity_path = run_dir / "source_identity.json"
    if run_dir.exists() and {item.name for item in run_dir.iterdir()} != {"source_identity.json"}:
        raise BenchmarkPlanError("prelaunch bridge failure directory contains unexpected runtime evidence")
    if not identity_path.is_file():
        raise BenchmarkPlanError("prelaunch bridge failure lacks its pre-simulator source identity")
    identity = _json(identity_path)
    frozen_identity = dict(prior_plan.get("source_identity", {}))
    observed_identity = dict(identity)
    frozen_identity.pop("captured_monotonic_ns", None)
    observed_identity.pop("captured_monotonic_ns", None)
    if observed_identity != frozen_identity or identity.get("capture_phase") != "before_simulator_launch":
        raise BenchmarkPlanError("prelaunch source identity does not match the frozen attempt source")
    if (run_dir / "result.json").exists():
        raise BenchmarkPlanError("prelaunch bridge failure unexpectedly has a result.json")
    ledger_path = plan_dir / "attempts.jsonl"
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger
    ledger = read_attempt_ledger(ledger_path, prior_plan["plan_sha256"])
    state = ledger["states"].get(entry_id)
    if not state or not state.get("started") or not state.get("finished") or state.get("adopted"):
        raise BenchmarkPlanError("bridge prelaunch failure is not one complete non-adopted ledger attempt")
    command = state["start"].get("payload", {}).get("command", [])
    if not isinstance(command, list):
        raise BenchmarkPlanError("failed bridge launcher command is malformed")
    expected_values = {
        "--output": str(run_dir.resolve()),
        "--benchmark-plan": str(prior_plan_path.resolve()),
        "--benchmark-entry-id": entry_id,
        "--algorithm": entry["method"],
        "--expected-sha256": entry["checkpoint_sha256"],
    }
    try:
        script_index = command.index(str(source_path))
        for option, expected in expected_values.items():
            if command[command.index(option) + 1] != expected:
                raise BenchmarkPlanError("failed launcher command differs from the frozen policy entry")
    except (ValueError, IndexError) as exc:
        raise BenchmarkPlanError("failed launcher command does not identify the frozen policy inputs") from exc
    if script_index != 1 or "--navigation-method" in command:
        raise BenchmarkPlanError("failed launcher command does not match the policy execution path")
    finish = state["finish"].get("payload", {})
    if (finish.get("result_status") != "FAIL"
            or finish.get("reason") != "runner_exit_1"
            or finish.get("runner_returncode") != 1
            or finish.get("timed_out") is not False
            or finish.get("outcome") is not None
            or finish.get("watchdog_expirations") is not None
            or finish.get("result_json_sha256") is not None
            or not isinstance(finish.get("elapsed_wall_s"), (int, float))
            or finish["elapsed_wall_s"] > 5.0):
        raise BenchmarkPlanError("ledger does not prove a short pre-simulator stamped-bridge failure")
    return {
        "failure_kind": "prelaunch_stamped_bridge_configuration_failure",
        "launcher_log_path": log_path.relative_to(root).as_posix(),
        "launcher_log_sha256": sha256_file(log_path),
        "attempts_path": ledger_path.relative_to(root).as_posix(),
        "attempts_sha256": sha256_file(ledger_path),
        "prior_plan_path": prior_plan_path.relative_to(root).as_posix(),
        "prior_plan_sha256": prior_plan["plan_sha256"],
        "entry_id": entry_id,
        "scenario_id": entry["scenario_id"],
        "method": entry["method"],
        "classification": "prelaunch_stamped_bridge_configuration_mismatch_no_sim_no_arm_no_motion",
        "failure": expected_error.removeprefix("ValueError: "),
        "verifier_source_path": source_relative,
        "verifier_source_sha256": source_sha,
        "bridge_config_source_path": bridge_relative,
        "bridge_config_source_sha256": bridge_sha,
        "bridge_validation_line": line_number(call_offsets[0]),
        "bridge_guard_line": line_number(guard_offsets[0]),
        "source_identity_path": identity_path.relative_to(root).as_posix(),
        "source_identity_sha256": sha256_file(identity_path),
        "attempt_start_event_sha256": state["start"]["event_sha256"],
        "attempt_finish_event_sha256": state["finish"]["event_sha256"],
    }


def verify_supersedable_nav2_parameter_prelaunch_failure(
    launcher_log_path: Path, workspace_root: Path
) -> dict:
    """Verify the frozen Nav2 runner rejected a config mismatch before simulator launch."""
    root = workspace_root.resolve()
    log_path = launcher_log_path.resolve()
    evidence_root = (root / "ai/evidence").resolve()
    if (not log_path.is_relative_to(evidence_root)
            or log_path.parent.name != "launcher_logs"
            or log_path.suffix != ".log"):
        raise BenchmarkPlanError("superseded Nav2 failure must be a launcher log under ai/evidence")
    plan_dir = log_path.parent.parent.resolve()
    prior_plan_path = plan_dir / "benchmark_plan.json"
    prior_plan = load_benchmark_plan(prior_plan_path)
    entry_id = log_path.stem
    entry = get_plan_entry(prior_plan, entry_id)
    if entry.get("method") != "nav2" or entry.get("split") != "held_out_test":
        raise BenchmarkPlanError("parameter-mismatch supersession is restricted to held-out Nav2")

    prearm_source = root / "ai/scripts/verify_navigation_safety.py"
    prearm_text = prearm_source.read_text(encoding="utf-8")
    prearm_sha = sha256_file(prearm_source)
    frozen_sources = {
        row.get("path"): row.get("sha256")
        for row in prior_plan.get("source_identity", {}).get("source_files", [])
    }
    prearm_relative = prearm_source.relative_to(root).as_posix()
    if frozen_sources.get(prearm_relative) != prearm_sha:
        raise BenchmarkPlanError("prearm verifier differs from the source frozen for this failure")
    validation_statement = 'raise ValueError("run parameters do not match the frozen held-out entry")'
    validation_lines = [index + 1 for index, line in enumerate(prearm_text.splitlines())
                        if line.strip() == validation_statement]
    if len(validation_lines) != 1:
        raise BenchmarkPlanError("frozen prearm source no longer has the exact held-out parameter gate")
    validation_line = validation_lines[0]
    log_text = log_path.read_text(encoding="utf-8")
    frame = f'File "{prearm_source}", line {validation_line}, in run'
    if frame not in log_text or validation_statement not in log_text or (
        "ValueError: run parameters do not match the frozen held-out entry" not in log_text
    ):
        raise BenchmarkPlanError("launcher log does not prove the frozen Nav2 parameter rejection")

    runner_snapshot = plan_dir / "prelaunch_source_snapshots" / "run_navigation_benchmark.py"
    runner_relative = "ai/scripts/run_navigation_benchmark.py"
    runner_sha = sha256_file(runner_snapshot) if runner_snapshot.is_file() else None
    if runner_sha is None or frozen_sources.get(runner_relative) != runner_sha:
        raise BenchmarkPlanError("frozen runner source snapshot is missing or does not match plan identity")
    runner_text = runner_snapshot.read_text(encoding="utf-8")
    nav2_marker = 'if method=="nav2":'
    nav2_start = runner_text.find(nav2_marker)
    nav2_else = runner_text.find("else:", nav2_start + len(nav2_marker))
    if nav2_start < 0 or nav2_else < 0:
        raise BenchmarkPlanError("frozen runner Nav2 command branch cannot be verified")
    nav2_branch = runner_text[nav2_start:nav2_else]
    if ("--policy-max-linear-mps" in nav2_branch
            or "--policy-max-angular-radps" in nav2_branch):
        raise BenchmarkPlanError("frozen runner did not exhibit the recorded missing-cap command defect")
    if ("policy_max_linear_mps: float = 0.02" not in prearm_text
            or "policy_max_angular_radps: float = 0.04" not in prearm_text):
        raise BenchmarkPlanError("prearm defaults differ from the command mismatch being superseded")

    run_dir = plan_dir / "attempts" / entry_id
    if run_dir.exists() and any(run_dir.iterdir()):
        raise BenchmarkPlanError("prelaunch failure directory contains runtime evidence")
    if (run_dir / "result.json").exists():
        raise BenchmarkPlanError("parameter mismatch unexpectedly produced a result.json")
    ledger_path = plan_dir / "attempts.jsonl"
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger
    ledger = read_attempt_ledger(ledger_path, prior_plan["plan_sha256"])
    state = ledger["states"].get(entry_id)
    if (not state or not state.get("started") or not state.get("finished")
            or state.get("adopted")):
        raise BenchmarkPlanError("Nav2 failure is not a complete attempt in the frozen ledger")
    command = state["start"].get("payload", {}).get("command", [])
    if (not isinstance(command, list) or "--navigation-method" not in command
            or command[command.index("--navigation-method") + 1] != "nav2"
            or "--benchmark-plan" not in command
            or command[command.index("--benchmark-plan") + 1] != str(prior_plan_path)
            or "--benchmark-entry-id" not in command
            or command[command.index("--benchmark-entry-id") + 1] != entry_id
            or "--policy-max-linear-mps" in command
            or "--policy-max-angular-radps" in command):
        raise BenchmarkPlanError("failed Nav2 invocation differs from the frozen missing-cap command")
    finish = state["finish"].get("payload", {})
    if (finish.get("result_status") != "FAIL"
            or finish.get("reason") != "runner_exit_1"
            or finish.get("runner_returncode") != 1
            or finish.get("timed_out") is not False
            or finish.get("outcome") is not None
            or finish.get("watchdog_expirations") is not None
            or finish.get("result_json_sha256") is not None
            or not isinstance(finish.get("elapsed_wall_s"), (int, float))
            or finish["elapsed_wall_s"] > 5.0):
        raise BenchmarkPlanError("ledger does not prove a short pre-simulator parameter rejection")
    return {
        "failure_kind": "prelaunch_parameter_mismatch",
        "launcher_log_path": log_path.relative_to(root).as_posix(),
        "launcher_log_sha256": sha256_file(log_path),
        "attempts_path": ledger_path.relative_to(root).as_posix(),
        "attempts_sha256": sha256_file(ledger_path),
        "prior_plan_path": prior_plan_path.relative_to(root).as_posix(),
        "prior_plan_sha256": prior_plan["plan_sha256"],
        "entry_id": entry_id,
        "scenario_id": entry["scenario_id"],
        "method": entry["method"],
        "classification": "prelaunch_frozen_parameter_mismatch_no_sim_no_arm_no_motion",
        "reason": "Nav2 runner omitted frozen 0.07/0.15 supervisor caps; prearm gate rejected defaults",
        "prearm_source_path": prearm_relative,
        "prearm_source_sha256": prearm_sha,
        "prearm_validation_line": validation_line,
        "runner_source_path": runner_relative,
        "runner_source_snapshot_path": runner_snapshot.relative_to(root).as_posix(),
        "runner_source_sha256": runner_sha,
        "attempt_start_event_sha256": state["start"]["event_sha256"],
        "attempt_finish_event_sha256": state["finish"]["event_sha256"],
    }

def verify_supersedable_policy_worker_environment_failure(
    result_path: Path, workspace_root: Path,
) -> dict:
    """Bind the exact Torch/typing_extensions worker import failure before Gazebo launch."""
    root = workspace_root.resolve()
    evidence_root = (root / "ai/evidence").resolve()
    result_path = result_path.resolve()
    if (not result_path.is_relative_to(evidence_root)
            or result_path.name != "result.json"):
        raise BenchmarkPlanError("worker prelaunch failure must be a result.json under ai/evidence")
    result = _json(result_path)
    reason = "RuntimeError('policy worker exited during pre-load (1)')"
    failure = result.get("failure_event")
    observers = result.get("observer_counts")
    if (result.get("result") != "FAIL" or result.get("reason") != reason
            or result.get("phase") != "stage_c_validation_world_navigation_episode"
            or not isinstance(failure, dict) or failure.get("reason") != reason
            or failure.get("supervisor_armed") is not False
            or failure.get("downstream_armed") is not False
            or failure.get("simulation_time_s") is not None
            or failure.get("readiness_evaluation") is not None
            or failure.get("policy_prearm_gate_checks") != []
            or not isinstance(observers, dict)
            or any(observers.get(key) != 0 for key in ("clock", "scan", "odom", "tf", "watchdog"))
            or observers.get("ros_clock_publishers") != 0
            or result.get("final_command_count") not in (None, 0)
            or result.get("nonzero_final_command_count") not in (None, 0)
            or result.get("nonzero_final_commands_after_stop") not in (None, 0)
            or (isinstance(result.get("episode"), dict)
                and result["episode"].get("outcome") is not None)):
        raise BenchmarkPlanError("worker result does not prove a prelaunch no-arm/no-motion failure")

    run_dir = result_path.parent
    if run_dir.parent.name != "attempts":
        raise BenchmarkPlanError("worker prelaunch result has an unexpected attempt directory")
    plan_dir = run_dir.parent.parent
    prior_plan_path = plan_dir / "benchmark_plan.json"
    prior_plan = load_benchmark_plan(prior_plan_path)
    entry_id = run_dir.name
    entry = get_plan_entry(prior_plan, entry_id)
    if (entry.get("scenario_id") != result.get("scenario_id")
            or entry.get("method") not in POLICY_METHODS
            or entry.get("split") != "held_out_test"):
        raise BenchmarkPlanError("worker failure differs from its frozen held-out policy entry")
    result_source = result.get("source_identity")
    expected_source = dict(prior_plan.get("source_identity", {}))
    normalized_source = dict(result_source) if isinstance(result_source, dict) else {}
    normalized_source.pop("captured_monotonic_ns", None)
    expected_source.pop("captured_monotonic_ns", None)
    if normalized_source != expected_source:
        raise BenchmarkPlanError("worker failure source identity differs from its frozen plan")

    worker_log_path = run_dir / "worker.log"
    if not worker_log_path.is_file():
        raise BenchmarkPlanError("worker prelaunch result lacks its import traceback")
    worker_log = worker_log_path.read_text(encoding="utf-8", errors="replace")
    expected_import_error = (
        "ImportError: cannot import name 'Format' from 'typing_extensions' "
        "(/usr/lib/python3/dist-packages/typing_extensions.py)"
    )
    if (expected_import_error not in worker_log
            or "/ai-venv/lib/python3.12/site-packages/torch/" not in worker_log):
        raise BenchmarkPlanError("worker traceback does not match the verified venv shadowing failure")
    worker_trace = run_dir / "worker.jsonl"
    if not worker_trace.is_file() or worker_trace.stat().st_size != 0:
        raise BenchmarkPlanError("worker prelaunch failure contains unexpected policy trace records")
    forbidden_runtime_artifacts = (
        "worker_identity.json", "launch.log", "simulation.cleanup.json",
        "supervisor.jsonl", "watchdog.jsonl", "gazebo_arm_client.jsonl",
        "independent_abort.trigger.json",
    )
    if any((run_dir / name).exists() for name in forbidden_runtime_artifacts):
        raise BenchmarkPlanError("worker prelaunch failure contains simulator or armed-runtime evidence")
    final_commands = run_dir / "final_commands.csv"
    if not final_commands.is_file():
        raise BenchmarkPlanError("worker prelaunch failure lacks final-command evidence")
    import csv
    with final_commands.open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            try:
                linear = float(row["linear_x"])
                angular = float(row["angular_z"])
            except (KeyError, TypeError, ValueError) as exc:
                raise BenchmarkPlanError("worker prelaunch final-command trace is malformed") from exc
            if linear != 0.0 or angular != 0.0:
                raise BenchmarkPlanError("worker prelaunch failure contains a nonzero final command")

    ledger_path = plan_dir / "attempts.jsonl"
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger
    ledger = read_attempt_ledger(ledger_path, prior_plan["plan_sha256"])
    state = ledger["states"].get(entry_id)
    if not state or not state["started"] or not state["finished"]:
        raise BenchmarkPlanError("worker prelaunch failure lacks a complete attempt ledger")
    finish = state["finish"].get("payload", {})
    result_sha = sha256_file(result_path)
    expected_log = (plan_dir / "launcher_logs" / (entry_id + ".log")).resolve()
    if (finish.get("result_status") != "FAIL"
            or finish.get("reason") != "runner_exit_1"
            or finish.get("runner_returncode") != 1
            or finish.get("timed_out") is not False
            or finish.get("outcome") is not None
            or finish.get("watchdog_expirations") is not None
            or finish.get("result_json_sha256") != result_sha
            or Path(finish.get("launcher_log", "")).resolve() != expected_log):
        raise BenchmarkPlanError("worker failure ledger does not match its preserved result")
    command = state["start"].get("payload", {}).get("command", [])
    def argument(name: str) -> str | None:
        try:
            return command[command.index(name) + 1]
        except (ValueError, IndexError):
            return None
    checkpoint = prior_plan.get("checkpoints", {}).get(entry["method"], {})
    if (argument("--benchmark-plan") != str(prior_plan_path.resolve())
            or argument("--benchmark-entry-id") != entry_id
            or argument("--algorithm") != entry["method"]
            or argument("--expected-sha256") != entry.get("checkpoint_sha256")
            or (checkpoint.get("path") and argument("--checkpoint") != checkpoint["path"])):
        raise BenchmarkPlanError("worker failure ledger command differs from its frozen entry")
    return {
        "result_path": result_path.relative_to(root).as_posix(),
        "result_sha256": result_sha,
        "worker_log_sha256": sha256_file(worker_log_path),
        "prior_plan_path": prior_plan_path.relative_to(root).as_posix(),
        "prior_plan_sha256": prior_plan["plan_sha256"],
        "entry_id": entry_id,
        "scenario_id": entry["scenario_id"],
        "method": entry["method"],
        "classification": "prelaunch_policy_worker_python_environment_failure_no_sim_no_arm_no_motion",
    }


def verify_supersedable_prelaunch_failure(result_path:Path,workspace_root:Path)->dict:
    result_path=result_path.resolve()
    if result_path.name == "result.json":
        result = _json(result_path)
        if result.get("reason") == "RuntimeError('policy worker exited during pre-load (1)')":
            return verify_supersedable_policy_worker_environment_failure(result_path, workspace_root)
    if result_path.suffix == ".log":
        log_text = result_path.read_text(encoding="utf-8")
        if "ModuleNotFoundError: No module named 'gz'" in log_text:
            return verify_supersedable_prelaunch_import_failure(result_path, workspace_root)
        if "ModuleNotFoundError: No module named 'robot_aplus_rl'" in log_text:
            return verify_supersedable_policy_prelaunch_import_failure(result_path, workspace_root)
        if "ValueError: installed stamped command bridge differs from the source configuration" in log_text:
            return verify_supersedable_stamped_bridge_prelaunch_failure(result_path, workspace_root)
        if "ValueError: run parameters do not match the frozen held-out entry" in log_text:
            return verify_supersedable_nav2_parameter_prelaunch_failure(result_path, workspace_root)
        raise BenchmarkPlanError("launcher log does not match a specifically verified prelaunch failure")
    root=workspace_root.resolve()
    evidence_root=(root/"ai/evidence").resolve()
    if not result_path.is_relative_to(evidence_root) or result_path.name!="result.json":
        raise BenchmarkPlanError("superseded failure must be a result.json under ai/evidence")
    result=_json(result_path)
    expected_reason="RuntimeError('simulation exited before readiness (1)')"
    failure=result.get("failure_event")
    observers=result.get("observer_counts")
    if (result.get("result")!="FAIL" or result.get("reason")!=expected_reason
            or result.get("phase")!="stage_c_validation_world_navigation_episode"
            or not isinstance(failure,dict) or failure.get("supervisor_armed") is not False
            or failure.get("downstream_armed") is not False or failure.get("simulation_time_s") is not None
            or not isinstance(observers,dict)
            or any(observers.get(key)!=0 for key in ("clock","scan","odom","tf","watchdog"))
            or observers.get("ros_clock_publishers")!=0
            or result.get("final_command_count") not in (None,0)
            or result.get("nonzero_final_command_count") not in (None,0)
            or result.get("nonzero_final_commands_after_stop") not in (None,0)):
        raise BenchmarkPlanError("prior result does not prove a no-arm, no-motion prelaunch failure")
    run_dir=result_path.parent
    if run_dir.parent.name!="attempts":
        raise BenchmarkPlanError("prior prelaunch result has an unexpected attempt directory")
    plan_dir=run_dir.parent.parent
    prior_plan_path=plan_dir/"benchmark_plan.json"
    old_plan=load_benchmark_plan(prior_plan_path)
    entry_id=run_dir.name
    entry=get_plan_entry(old_plan,entry_id)
    if entry.get("scenario_id")!=result.get("scenario_id"):
        raise BenchmarkPlanError("prior prelaunch failure scenario does not match its immutable entry")
    launch_error="alternate scan cadence requires an isolated Stage C validation world"
    run_launch_log=run_dir/"launch.log"
    if not run_launch_log.is_file() or launch_error not in run_launch_log.read_text(encoding="utf-8"):
        raise BenchmarkPlanError("prior launch log does not prove the known scan-cadence configuration rejection")
    commands_path=run_dir/"final_commands.csv"
    if not commands_path.is_file():
        raise BenchmarkPlanError("prior prelaunch result lacks final-command evidence")
    import csv
    with commands_path.open(encoding="utf-8",newline="") as stream:
        for row in csv.DictReader(stream):
            try:
                linear=float(row["linear_x"]);angular=float(row["angular_z"])
            except (KeyError,TypeError,ValueError) as exc:
                raise BenchmarkPlanError("prior final-command trace is malformed") from exc
            if linear!=0.0 or angular!=0.0:
                raise BenchmarkPlanError("prior prelaunch failure contains a nonzero final command")
    cleanup_path=run_dir/"simulation.cleanup.json"
    cleanup=_json(cleanup_path)
    if cleanup.get("remaining_live_members")!=[]:
        raise BenchmarkPlanError("prior prelaunch failure process cleanup is incomplete")
    ledger_path=plan_dir/"attempts.jsonl"
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger
    ledger=read_attempt_ledger(ledger_path,old_plan["plan_sha256"])
    if set(ledger["states"])!={entry_id}:
        raise BenchmarkPlanError("prior plan contains unexpected additional attempt states")
    state=ledger["states"][entry_id]
    finish=state.get("finish",{})
    payload=finish.get("payload",{})
    result_sha=sha256_file(result_path)
    expected_log=(plan_dir/"launcher_logs"/(entry_id+".log")).resolve()
    if (not state["started"] or not state["finished"] or payload.get("result_status")!="FAIL"
            or payload.get("reason")!="runner_exit_1"
            or payload.get("result_json_sha256")!=result_sha
            or Path(payload.get("launcher_log","")).resolve()!=expected_log):
        raise BenchmarkPlanError("prior attempt ledger does not match the no-motion prelaunch failure")
    start_command=state["start"].get("payload",{}).get("command",[])
    if ("--benchmark-plan" not in start_command or str(prior_plan_path.resolve()) not in start_command
            or "--benchmark-entry-id" not in start_command or entry_id not in start_command):
        raise BenchmarkPlanError("prior attempt ledger command does not match its frozen entry")
    return {
        "result_path":result_path.relative_to(root).as_posix(),
        "result_sha256":result_sha,
        "prior_plan_path":prior_plan_path.relative_to(root).as_posix(),
        "prior_plan_sha256":old_plan["plan_sha256"],
        "entry_id":entry_id,
        "scenario_id":entry["scenario_id"],
        "method":entry["method"],
        "classification":"prelaunch_infrastructure_failure_no_arm_no_motion",
        "launch_error":launch_error,
    }



def verify_supersedable_runtime_failure(result_path: Path, workspace_root: Path) -> dict:
    """Bind a failed runtime attempt with no navigation outcome for an audited replacement."""
    root = workspace_root.resolve()
    evidence_root = (root / "ai/evidence").resolve()
    result_path = result_path.resolve()
    if not result_path.is_relative_to(evidence_root) or result_path.name != "result.json":
        raise BenchmarkPlanError("runtime failure must be a result.json under ai/evidence")
    result = _json(result_path)
    expected_reason = "ValueError('terminal drain missed its simulation cutoff region')"
    plugin_path_reason = "ValueError('loaded watchdog does not match the frozen benchmark plugin')"
    localization_reason = (
        "RuntimeError('readiness/watchdog failed during navigation episode: "
        "map_odom_tf_invalid_or_unsynchronized')"
    )
    failure = result.get("failure_event")
    failure_reason = result.get("reason")
    is_plugin_path_failure = failure_reason == plugin_path_reason
    is_localization_failure = failure_reason == localization_reason
    if (result.get("result") != "FAIL"
            or failure_reason not in {expected_reason, localization_reason, plugin_path_reason}
            or not isinstance(failure, dict) or failure.get("reason") != failure_reason
            or (isinstance(result.get("episode"), dict)
                and result["episode"].get("outcome") is not None)):
        raise BenchmarkPlanError("prior runtime failure contains a navigation outcome or unsupported failure")
    run_dir = result_path.parent
    if run_dir.parent.name != "attempts":
        raise BenchmarkPlanError("runtime failure has an unexpected attempt directory")
    prior_plan_path = run_dir.parent.parent / "benchmark_plan.json"
    prior_plan = load_benchmark_plan(prior_plan_path)
    entry_id = run_dir.name
    entry = get_plan_entry(prior_plan, entry_id)
    method = entry.get("method")
    if (entry.get("scenario_id") != result.get("scenario_id")
            or method not in POLICY_METHODS
            or entry.get("split") != "held_out_test"):
        raise BenchmarkPlanError("runtime failure identity differs from its frozen held-out entry")
    result_source = result.get("source_identity")
    expected_source = dict(prior_plan.get("source_identity", {}))
    normalized_source = dict(result_source) if isinstance(result_source, dict) else {}
    normalized_source.pop("captured_monotonic_ns", None)
    expected_source.pop("captured_monotonic_ns", None)
    if normalized_source != expected_source:
        raise BenchmarkPlanError("runtime failure source identity differs from its frozen plan")
    supervisor_path = run_dir / "supervisor.jsonl"
    watchdog_path = run_dir / "watchdog.jsonl"
    if (not watchdog_path.is_file()
            or (not is_plugin_path_failure and not supervisor_path.is_file())):
        raise BenchmarkPlanError("runtime failure is missing command or watchdog traces")
    fault_rows = []
    latch_rows = []
    if supervisor_path.is_file():
        with supervisor_path.open(encoding="utf-8") as stream:
            for line in stream:
                if not line.endswith("\n"):
                    raise BenchmarkPlanError("runtime failure supervisor trace has an incomplete row")
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise BenchmarkPlanError("runtime failure supervisor trace row is malformed")
                if (row.get("event") == "gazebo_clock_monitor_fault_latched"
                        and row.get("fault") == "clock_monitor_timestamp_invalid"):
                    fault_rows.append(row)
                if row.get("event") == "scheduled_simulation_stop_latched":
                    latch_rows.append(row)
    stop_evidence_status = "not_applicable"
    plugin_record = {}
    if is_plugin_path_failure:
        readiness = failure.get("readiness_evaluation")
        counts = result.get("observer_counts")
        if (failure.get("supervisor_armed") is not False
                or failure.get("downstream_armed") is not False
                or not isinstance(readiness, dict) or readiness.get("failures") != []
                or not isinstance(failure.get("simulation_time_s"), (int, float))
                or failure["simulation_time_s"] <= 0
                or result.get("phase") != "stage_c_validation_world_navigation_episode"
                or result.get("episode") is not None
                or not isinstance(counts, dict)
                or any(not isinstance(counts.get(name), int) or counts[name] <= 0
                       for name in ("clock", "scan", "odom", "tf", "watchdog"))
                or counts.get("ros_clock_publishers") != 1
                or counts.get("nav2_commands") != 0
                or counts.get("nav2_command_rejections") != 0
                or counts.get("freshness_failures") != []):
            raise BenchmarkPlanError("watchdog path failure is not the recorded unarmed pre-arm rejection")
        loaded_path = run_dir / "loaded_plugin_identity.json"
        if not loaded_path.is_file():
            raise BenchmarkPlanError("watchdog path failure lacks loaded-plugin identity evidence")
        loaded = _json(loaded_path)
        frozen_plugin = prior_plan.get("runtime_plugin")
        if not isinstance(frozen_plugin, dict):
            raise BenchmarkPlanError("prior plan lacks its frozen watchdog identity")
        expected_path = Path(frozen_plugin.get("path", "")).resolve()
        mapped_path = Path(loaded.get("mapped_library_path", "")).resolve()
        frozen_sha = frozen_plugin.get("sha256")
        ready = loaded.get("ready_event")
        process = loaded.get("process_identity")
        map_lines = loaded.get("matching_maps_lines")
        if (not expected_path.is_file() or not mapped_path.is_file()
                or not isinstance(frozen_sha, str)
                or sha256_file(expected_path) != frozen_sha
                or expected_path == mapped_path
                or loaded.get("expected_library_sha256") != frozen_sha
                or loaded.get("mapped_library_sha256") != frozen_sha
                or sha256_file(mapped_path) != frozen_sha
                or not isinstance(ready, dict)
                or ready.get("configured") is not True
                or ready.get("benchmark_navigation") is not True
                or ready.get("motion_qualification") is not False
                or ready.get("navigation_qualification") is not False
                or not isinstance(process, dict)
                or process.get("pid") != ready.get("pid")
                or not isinstance(process.get("argv"), list)
                or not any(isinstance(arg, str) and "gz sim -r" in arg for arg in process["argv"])
                or not isinstance(map_lines, list) or not map_lines
                or any(not isinstance(row, dict)
                       or Path(row.get("path", "")).resolve() != mapped_path for row in map_lines)):
            raise BenchmarkPlanError("loaded watchdog identity does not prove the exact frozen binary/path mismatch")
        watchdog_rows = []
        with watchdog_path.open(encoding="utf-8") as stream:
            for line in stream:
                if not line.endswith("\n"):
                    raise BenchmarkPlanError("watchdog trace has an incomplete row")
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise BenchmarkPlanError("watchdog trace row is malformed")
                watchdog_rows.append(row)
        if ([row.get("event") for row in watchdog_rows] != ["configure", "qualification_mode"]
                or any(row.get("pid") != process["pid"] for row in watchdog_rows)
                or watchdog_rows[-1].get("state") != "benchmark_navigation"):
            raise BenchmarkPlanError("watchdog trace shows activity beyond pre-arm configuration")
        command_headers = {
            "policy_candidates.csv": ["receipt_wall", "created_monotonic_s", "linear_x", "angular_z",
                                      "created_monotonic_ns"],
            "final_commands.csv": ["receipt_wall", "linear_x", "angular_z"],
            "nav2_commands.csv": ["receipt_monotonic_s", "sequence", "source_sim_ns", "current_sim_s",
                                  "linear_x", "angular_z", "decision", "reason"],
            "episode_trajectory.csv": ["receipt_monotonic_s", "simulation_time_s", "gt_x_m", "gt_y_m",
                                       "gt_yaw_rad", "odom_linear_mps", "odom_angular_radps",
                                       "goal_distance_m", "goal_hold_sim_s", "path_length_m", "outcome",
                                       "odom_row_index", "odom_receipt_monotonic_s", "odom_simulation_time_s",
                                       "odom_offset_sim_s", "odom_interval_is_stopped",
                                       "odom_interval_sample_count", "odom_coverage_sim_time_s"],
        }
        for name, expected_header in command_headers.items():
            path = run_dir / name
            try:
                with path.open(newline="", encoding="utf-8") as stream:
                    rows = list(csv.reader(stream))
            except (OSError, csv.Error) as exc:
                raise BenchmarkPlanError(f"cannot read pre-arm evidence {name}: {exc}") from exc
            if rows != [expected_header]:
                raise BenchmarkPlanError(f"watchdog path failure contains command or episode rows in {name}")
        try:
            with (run_dir / "odometry_samples.csv").open(newline="", encoding="utf-8") as stream:
                odometry_rows = list(csv.DictReader(stream))
            if len(odometry_rows) < 2:
                raise BenchmarkPlanError("watchdog path failure lacks continuous odometry samples")
            odometry = {
                name: [float(row[name]) for row in odometry_rows]
                for name in ("x", "y", "yaw", "linear_mps", "angular_radps")
            }
        except (OSError, csv.Error, KeyError, TypeError, ValueError) as exc:
            raise BenchmarkPlanError(f"watchdog path failure odometry is malformed: {exc}") from exc
        if any(not all(math.isfinite(value) for value in values) for values in odometry.values()):
            raise BenchmarkPlanError("watchdog path failure odometry contains non-finite values")
        pose_spans = {name: max(odometry[name]) - min(odometry[name]) for name in ("x", "y", "yaw")}
        max_rate = max(max(map(abs, odometry[name])) for name in ("linear_mps", "angular_radps"))
        if max(max(pose_spans.values()), max_rate) > 1e-9:
            raise BenchmarkPlanError("watchdog path failure odometry indicates motion beyond numeric noise")
        cleanup_paths = [run_dir / "simulation.cleanup.json", run_dir / "worker.cleanup.json"]
        for cleanup_path in cleanup_paths:
            if (not cleanup_path.is_file()
                    or _json(cleanup_path).get("remaining_live_members") != []):
                raise BenchmarkPlanError("watchdog path failure lacks clean simulation and worker teardown")
        plugin_record = {
            "classification": "prearm_frozen_watchdog_path_mismatch_no_navigation_outcome",
            "loaded_plugin_identity_path": loaded_path.resolve().relative_to(root).as_posix(),
            "loaded_plugin_identity_sha256": sha256_file(loaded_path),
            "expected_plugin_path": expected_path.as_posix(),
            "mapped_plugin_path": mapped_path.as_posix(),
            "plugin_sha256": frozen_sha,
            "cleanup_sha256": {path.name: sha256_file(path) for path in cleanup_paths},
            "odometry_pose_spans": pose_spans,
            "max_abs_odometry_rate": max_rate,
            "watchdog_expirations": 0,
        }
    elif is_localization_failure:
        readiness = failure.get("readiness_evaluation")
        failure_id = failure.get("event_id")
        if (failure.get("supervisor_armed") is not True
                or failure.get("downstream_armed") is not True
                or not isinstance(readiness, dict)
                or readiness.get("failures") != ["map_odom_tf_invalid_or_unsynchronized"]
                or readiness.get("map_odom_selected") is not None):
            raise BenchmarkPlanError("localization runtime failure lacks the exact map-to-odom readiness failure")
        trigger_path = run_dir / "independent_abort.trigger.json"
        abort_events_path = run_dir / "independent_abort_events.jsonl"
        stop_observation_path = run_dir / "exception_stop_observation.json"
        if not trigger_path.is_file() or not abort_events_path.is_file() or not stop_observation_path.is_file():
            raise BenchmarkPlanError("localization runtime failure lacks abort and stop-observation evidence")
        trigger = _json(trigger_path)
        if (trigger.get("event_id") != failure_id
                or trigger.get("reason") != "stage_c_runner_exception"
                or trigger.get("monotonic_ns") != failure.get("monotonic_ns")):
            raise BenchmarkPlanError("independent-abort trigger does not match the localization failure")
        abort_events = []
        with abort_events_path.open(encoding="utf-8") as stream:
            for line in stream:
                if not line.endswith("\n"):
                    raise BenchmarkPlanError("independent-abort trace has an incomplete row")
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise BenchmarkPlanError("independent-abort trace row is malformed")
                if row.get("event_id") == failure_id:
                    abort_events.append(row)
        triggered = [row for row in abort_events if row.get("event") == "abort_triggered"]
        results = [row for row in abort_events if row.get("event") == "abort_service_result"]
        if (len(triggered) != 1 or len(results) != 1
                or results[0].get("transport") != "gazebo_native"
                or results[0].get("success") is not True
                or results[0].get("response") is not True):
            raise BenchmarkPlanError("localization failure lacks a successful native independent-abort receipt")
        stop_observation = _json(stop_observation_path)
        velocity = stop_observation.get("latest_odometry_velocity")
        if (stop_observation.get("event_id") != failure_id
                or stop_observation.get("snapshot_wall_s", 0) < failure.get("wall_s", 0)
                or stop_observation.get("latest_watchdog_state") != "emergency_stop"
                or stop_observation.get("latest_watchdog_wheel_targets_zero") is not True
                or velocity != [0.0, 0.0]):
            raise BenchmarkPlanError("localization failure lacks a later zero-target stopped-state snapshot")
        stop_evidence_status = (
            "stopped_snapshot_observed_dwell_not_verified"
            if stop_observation.get("stop_latency_verified") is not True
            else "stopped_snapshot_observed"
        )
    elif (len(fault_rows) != 1 or len(latch_rows) != 1
            or latch_rows[0].get("clock_valid") is not False
            or fault_rows[0].get("monotonic_ns", 0) >= latch_rows[0].get("monotonic_ns", 0)):
        raise BenchmarkPlanError("runtime failure lacks the recorded fail-closed clock-monitor sequence")
    ledger_path = prior_plan_path.parent / "attempts.jsonl"
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger
    ledger = read_attempt_ledger(ledger_path, prior_plan["plan_sha256"])
    state = ledger["states"].get(entry_id)
    start_command = ((state or {}).get("start", {}).get("payload", {}).get("command", []))
    finish = (state or {}).get("finish", {})
    payload = finish.get("payload", {})
    result_sha = sha256_file(result_path)
    if (not isinstance(start_command, list)
            or "--benchmark-plan" not in start_command
            or str(prior_plan_path.resolve()) not in start_command
            or "--benchmark-entry-id" not in start_command
            or entry_id not in start_command
            or "--scenario-id" not in start_command
            or entry["scenario_id"] not in start_command
            or "--algorithm" not in start_command
            or method not in start_command):
        raise BenchmarkPlanError("runtime failure attempt command differs from its frozen entry")
    if (not state or not state.get("started") or not state.get("finished")
            or payload.get("result_status") != "FAIL"
            or payload.get("runner_result_status") != "FAIL"
            or payload.get("reason") != "runner_exit_1"
            or payload.get("runner_returncode") != 1
            or payload.get("timed_out") is not False
            or payload.get("outcome") is not None
            or payload.get("result_json_sha256") != result_sha
            or Path(payload.get("run_directory", "")).resolve() != run_dir.resolve()):
        raise BenchmarkPlanError("runtime failure ledger does not attest an outcome-free runner failure")
    if is_plugin_path_failure:
        launcher_log = Path(payload.get("launcher_log", "")).resolve()
        if (not launcher_log.is_file()
                or not launcher_log.is_relative_to(evidence_root)
                or sha256_file(launcher_log) != payload.get("launcher_log_sha256")
                or "ValueError: loaded watchdog does not match the frozen benchmark plugin" not in
                   launcher_log.read_text(encoding="utf-8", errors="replace")
                or payload.get("watchdog_expirations") != 0
                or payload.get("watchdog_jsonl_sha256") != sha256_file(watchdog_path)):
            raise BenchmarkPlanError("watchdog path failure ledger or launcher log does not bind the exact rejection")
        plugin_record["launcher_log_path"] = launcher_log.relative_to(root).as_posix()
        plugin_record["launcher_log_sha256"] = sha256_file(launcher_log)
    return {
        "result_path": result_path.relative_to(root).as_posix(),
        "result_sha256": result_sha,
        "prior_plan_path": prior_plan_path.resolve().relative_to(root).as_posix(),
        "prior_plan_sha256": prior_plan["plan_sha256"],
        "entry_id": entry_id,
        "scenario_id": entry["scenario_id"],
        "method": entry["method"],
        "classification": (
            plugin_record.get("classification") if is_plugin_path_failure else
            "localization_freshness_safety_failure_without_navigation_outcome"
            if is_localization_failure else "runtime_safety_failure_without_navigation_outcome"
        ),
        "reason": failure_reason,
        **({"stop_evidence_status": stop_evidence_status} if is_localization_failure else {}),
        "supervisor_trace_sha256": sha256_file(supervisor_path) if supervisor_path.is_file() else None,
        "watchdog_trace_sha256": sha256_file(watchdog_path),
        **({key: value for key, value in plugin_record.items() if key != "classification"}
           if is_plugin_path_failure else {}),
        "source_changes": [],
    }


ADOPTION_ALLOWED_SOURCE_PATHS = {
    "ai/scripts/ingest_navigation_results.py",
    "ai/scripts/prepare_navigation_benchmark.py",
    "ai/scripts/run_navigation_benchmark.py",
    "ai/src/robot_aplus_rl/benchmark_result_ingestion.py",
    "ai/src/robot_aplus_rl/navigation_benchmark_plan.py",
    "ai/src/robot_aplus_rl/navigation_benchmark_ledger.py",
    "ai/src/robot_aplus_rl/ros_policy_inputs.py",
}

# This exact FIFO trace-visibility barrier change affects only pre-arm candidate
# correlation. Pin both complete file hashes so unrelated changes to these runtime
# modules remain incompatible with adoption.
PREARM_TRACE_BARRIER_ADOPTION_SOURCE_HASHES = {
    "ai/scripts/verify_navigation_safety.py": (
        "4ae988e16230d6836484683bc478d64dee87747eeaaea223945dd710558cd9fc",
        "6cf3fb6d38b23cc4fe87303772b4a11fe66d25ad67b88c5b1547f5583dc33e56",
    ),
    "ai/src/robot_aplus_rl/command_trace.py": (
        "c2edd45b5544f4c2b704eaf3dab4977c836211ab6bff7861eed1dad1e8338cd4",
        "beab3ba1a0612765a33746822e03578f1b9e2ac9de5197c14b2794288fef93ee",
    ),
    "ai/src/robot_aplus_rl/policy_trace.py": (
        "492e6e8aef1ed72b85ef707a21585fbb497e7343ed453b4633dbfefa12a6b1cc",
        "15b8bde97d353a8e4513b46888bdbaa32ff4e6e787cc6376d77caa9f61b6c2b4",
    ),
    "ai/src/robot_aplus_rl/ros_policy_worker.py": (
        "a334b42ddc2d8cf8e6a370bb2e1edc0c4f4d6cd02b01d4ac014642314d79e79d",
        "2ae72ef25ee58ac7c6b67ecd38e72ddc89d9f35a7c7a16cc00cc90424b74c4ea",
    ),
}


# Exact functional-renaming correspondence for retained historical descriptors.
# Use only for allowlist membership; preserve original paths and hashes in deltas.
LEGACY_ADOPTION_SOURCE_PATHS = {
    "ai/scripts/ingest_stage_c_results.py": "ai/scripts/ingest_navigation_results.py",
    "ai/scripts/prepare_stage_c_benchmark.py": "ai/scripts/prepare_navigation_benchmark.py",
    "ai/scripts/run_stage_c_benchmark.py": "ai/scripts/run_navigation_benchmark.py",
    "ai/src/robot_aplus_rl/stage_c_result_ingestion.py": "ai/src/robot_aplus_rl/benchmark_result_ingestion.py",
    "ai/src/robot_aplus_rl/stage_c_benchmark_plan.py": "ai/src/robot_aplus_rl/navigation_benchmark_plan.py",
    "ai/src/robot_aplus_rl/stage_c_benchmark_ledger.py": "ai/src/robot_aplus_rl/navigation_benchmark_ledger.py",
}


def _source_file_changes(previous: dict, current: dict) -> list[dict[str, str]]:
    for key in ("git_head", "boot_id", "source_status_sha256"):
        if previous.get(key) != current.get(key):
            raise BenchmarkPlanError(f"prior result adoption source identity differs at {key}")
    old_files = {row["path"]: row["sha256"] for row in previous.get("source_files", [])}
    new_files = {row["path"]: row["sha256"] for row in current.get("source_files", [])}
    if set(old_files) != set(new_files):
        raise BenchmarkPlanError("prior result adoption source file set changed")
    changes = [
        {"path": path, "prior_sha256": old_files[path], "current_sha256": new_files[path]}
        for path in sorted(old_files)
        if old_files[path] != new_files[path]
    ]
    def is_supported_change(row: dict[str, str]) -> bool:
        path = LEGACY_ADOPTION_SOURCE_PATHS.get(row["path"], row["path"])
        if path in ADOPTION_ALLOWED_SOURCE_PATHS:
            return True
        pinned = PREARM_TRACE_BARRIER_ADOPTION_SOURCE_HASHES.get(path)
        return pinned == (row["prior_sha256"], row["current_sha256"])

    if not changes:
        previous_identity = {key: value for key, value in previous.items()
                             if key != "captured_monotonic_ns"}
        current_identity = {key: value for key, value in current.items()
                            if key != "captured_monotonic_ns"}
        if previous_identity != current_identity:
            raise BenchmarkPlanError("unchanged source files have different source identities")
        return []
    if any(not is_supported_change(row) for row in changes):
        raise BenchmarkPlanError("prior result source changes exceed the adoption compatibility allowlist")
    return changes



def _same_schedule_entry_except_source_scoped_id(prior: dict, current: dict) -> bool:
    prior_identity = {key: value for key, value in prior.items() if key != "entry_id"}
    current_identity = {key: value for key, value in current.items() if key != "entry_id"}
    return prior_identity == current_identity

def verify_revalidated_heldout_result(
    result_path: Path,
    validation_receipt_path: Path,
    workspace_root: Path,
    current_checked: dict,
    expected_entry: dict,
) -> dict:
    """Revalidate and bind one earlier held-out attempt to a new immutable plan."""
    root = workspace_root.resolve()
    evidence_root = (root / "ai/evidence").resolve()
    result_path = result_path.resolve()
    validation_receipt_path = validation_receipt_path.resolve()
    if (not result_path.is_relative_to(evidence_root) or result_path.name != "result.json"
            or not validation_receipt_path.is_relative_to(evidence_root)
            or validation_receipt_path.name != "validation_receipt.json"):
        raise BenchmarkPlanError("adopted result and validation receipt must be preserved under ai/evidence")
    run_dir = result_path.parent
    prior_plan_path = (run_dir.parent.parent / "benchmark_plan.json").resolve()
    if not prior_plan_path.is_file():
        raise BenchmarkPlanError("adopted result has no sibling immutable prior plan")
    prior_plan = load_benchmark_plan(prior_plan_path)
    prior_plan_sha = prior_plan["plan_sha256"]
    result = _json(result_path)
    prior_entry_id = result.get("benchmark_entry_id")
    if (result.get("benchmark_plan_sha256") != prior_plan_sha
            or not isinstance(prior_entry_id, str)
            or run_dir.name != prior_entry_id):
        raise BenchmarkPlanError("adopted result does not match its prior immutable plan entry")
    prior_entry = get_plan_entry(prior_plan, prior_entry_id)
    if not _same_schedule_entry_except_source_scoped_id(prior_entry, expected_entry):
        raise BenchmarkPlanError(
            "adopted result scenario, method, or frozen evaluation identity differs from the new schedule"
        )
    if (prior_plan.get("config_sha256") != current_checked["hashes"]
            or prior_plan.get("checkpoints") != current_checked["checkpoints"]
            or prior_plan.get("runtime_plugin", {}).get("sha256")
                != current_checked["hashes"].get("watchdog_plugin")
            or Path(prior_plan.get("runtime_plugin", {}).get("path", "")).resolve()
                != Path(current_checked["plugin"]).resolve()
            or prior_plan.get("policy_runtime_profile")
                != current_checked.get("policy_runtime_profile")):
        raise BenchmarkPlanError("adopted result configuration, checkpoint, or plugin differs from current plan")
    prior_source = prior_plan.get("source_identity", {})
    run_source = result.get("source_identity")
    normalized_run_source = dict(run_source) if isinstance(run_source, dict) else {}
    normalized_prior_source = dict(prior_source)
    normalized_run_source.pop("captured_monotonic_ns", None)
    normalized_prior_source.pop("captured_monotonic_ns", None)
    if normalized_run_source != normalized_prior_source:
        raise BenchmarkPlanError("adopted result source identity differs from its prior plan")
    source_changes = _source_file_changes(prior_source, current_checked["source_identity"])

    method = result.get("navigation_method")
    if method is None:
        policy = result.get("policy")
        method = policy.get("algorithm") if isinstance(policy, dict) else policy
    episode = result.get("episode")
    outcome = episode.get("outcome") if isinstance(episode, dict) else None
    if (result.get("result") != "PASS" or result.get("scenario_id") != expected_entry.get("scenario_id")
            or str(method).lower() != expected_entry.get("method")
            or outcome not in {"success", "collision", "timeout"}
            or result.get("nonzero_final_commands_after_terminal", 0) != 0):
        raise BenchmarkPlanError("adopted run is not a complete non-safety episode result")

    prior_ledger_path = prior_plan_path.parent / "attempts.jsonl"
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger
    prior_ledger = read_attempt_ledger(prior_ledger_path, prior_plan_sha)
    state = prior_ledger["states"].get(prior_entry_id)
    if not state or not state["started"] or not state["finished"] or state.get("adopted"):
        raise BenchmarkPlanError("adopted result lacks one completed prior ledger attempt")
    finish = state["finish"]
    finish_payload = finish.get("payload", {})
    result_sha = sha256_file(result_path)
    validation_only_failure = (
        finish_payload.get("result_status") == "FAIL"
        and finish_payload.get("runner_result_status") == "PASS"
        and str(finish_payload.get("reason", "")).startswith("evidence_validation:")
        and finish_payload.get("runner_returncode") == 0
        and finish_payload.get("timed_out") is False
        and finish_payload.get("watchdog_expirations") == 0
        and finish_payload.get("outcome") == outcome
        and finish_payload.get("result_json_sha256") == result_sha
        and Path(finish_payload.get("run_directory", "")).resolve() == run_dir
    )
    completed_prior_attempt = (
        finish_payload.get("result_status") == "PASS"
        and finish_payload.get("runner_result_status") == "PASS"
        and finish_payload.get("reason") is None
        and finish_payload.get("runner_returncode") == 0
        and finish_payload.get("timed_out") is False
        and finish_payload.get("watchdog_expirations") == 0
        and finish_payload.get("outcome") == outcome
        and finish_payload.get("result_json_sha256") == result_sha
        and Path(finish_payload.get("run_directory", "")).resolve() == run_dir
    )
    if not (validation_only_failure or completed_prior_attempt):
        raise BenchmarkPlanError("prior ledger does not prove a completed or validation-only result for this episode")
    start_command = state["start"].get("payload", {}).get("command", [])
    if (not isinstance(start_command, list) or "--benchmark-plan" not in start_command
            or str(prior_plan_path) not in start_command
            or "--benchmark-entry-id" not in start_command or prior_entry_id not in start_command):
        raise BenchmarkPlanError("prior ledger command is not bound to the result's immutable entry")

    receipt_document = _json(validation_receipt_path)
    receipt_aggregate_path = validation_receipt_path.parent / "aggregate_metrics.json"
    aggregate_document = _json(receipt_aggregate_path)
    if (receipt_document.get("runs") is None or len(receipt_document["runs"]) != 1
            or aggregate_document.get("benchmark_plan_sha256") != prior_plan_sha
            or aggregate_document.get("complete_coverage") is not False
            or aggregate_document.get("expected_split") != "held_out_test"):
        raise BenchmarkPlanError("offline revalidation receipt is not a single-run held-out receipt")

    from robot_aplus_rl.benchmark_result_ingestion import ingest_navigation_runs
    ingested = ingest_navigation_runs(
        [run_dir],
        workspace_root=root,
        scenario_manifest=Path(prior_plan["config_paths"]["scenario_manifest"]),
        policy_manifest=Path(prior_plan["config_paths"]["policy_manifest"]),
        protocol=Path(prior_plan["config_paths"]["protocol"]),
        runtime_contract=Path(prior_plan["config_paths"]["runtime_contract"]),
        expected_split="held_out_test",
        benchmark_plan_path=prior_plan_path,
        require_complete_coverage=False,
        allow_historical_source_for_revalidation=True,
    )
    computed_receipt = dict(ingested["receipts"][0])
    computed_receipt["benchmark_entry_id"] = prior_entry_id
    expected_aggregate = {
        key: value for key, value in ingested.items()
        if key not in {"episode_rows", "receipts"}
    }
    json_aggregate = json.loads(json.dumps(expected_aggregate))
    if receipt_document["runs"] != [computed_receipt] or aggregate_document != json_aggregate:
        raise BenchmarkPlanError("offline validation receipt does not match current raw-evidence revalidation")
    if ingested["episode_rows"][0].get("watchdog_expirations") != 0:
        raise BenchmarkPlanError("adopted run contains a watchdog expiration")

    evidence_hashes = computed_receipt["evidence_sha256"]
    for name, expected_sha in evidence_hashes.items():
        evidence_path = run_dir / name
        if not evidence_path.is_file() or sha256_file(evidence_path) != expected_sha:
            raise BenchmarkPlanError(f"adopted raw evidence changed: {name}")
    try:
        receipt_relative = validation_receipt_path.relative_to(root).as_posix()
        aggregate_relative = receipt_aggregate_path.relative_to(root).as_posix()
        result_relative = result_path.relative_to(root).as_posix()
        prior_plan_relative = prior_plan_path.relative_to(root).as_posix()
    except ValueError as exc:
        raise BenchmarkPlanError("adoption evidence path is outside the workspace") from exc
    return {
        "entry_id": expected_entry["entry_id"],
        "result_path": result_relative,
        "result_sha256": result_sha,
        "prior_plan_path": prior_plan_relative,
        "prior_plan_sha256": prior_plan_sha,
        "prior_entry_id": prior_entry_id,
        "prior_entry_sha256": digest(prior_entry),
        "prior_finish_event_sha256": finish["event_sha256"],
        "prior_source_identity_sha256": digest(prior_source),
        "source_changes": source_changes,
        "validation_receipt_path": receipt_relative,
        "validation_receipt_sha256": sha256_file(validation_receipt_path),
        "aggregate_metrics_path": aggregate_relative,
        "aggregate_metrics_sha256": sha256_file(receipt_aggregate_path),
        "evidence_sha256": evidence_hashes,
        "result_provenance": (
            "offline_revalidated_prior_attempt" if validation_only_failure
            else "completed_prior_attempt_revalidated"
        ),
        "scenario_id": expected_entry["scenario_id"],
        "method": expected_entry["method"],
        "outcome": outcome,
        "world_sha256": expected_entry["world_sha256"],
        "map_yaml_sha256": expected_entry["map_yaml_sha256"],
        "map_image_sha256": expected_entry["map_image_sha256"],
        "checkpoint_sha256": expected_entry["checkpoint_sha256"],
        "method_config_sha256": expected_entry["method_config_sha256"],
    }


def _validate_adopted_reference(plan: dict, root: Path, adoption: dict) -> None:
    required = (
        "entry_id", "result_path", "result_sha256", "prior_plan_path", "prior_plan_sha256",
        "prior_entry_id", "prior_entry_sha256", "prior_finish_event_sha256",
        "prior_source_identity_sha256", "validation_receipt_path",
        "validation_receipt_sha256", "aggregate_metrics_path", "aggregate_metrics_sha256",
        "evidence_sha256", "source_changes",
    )
    if any(key not in adoption for key in required):
        raise BenchmarkPlanError("adopted result descriptor is incomplete")
    evidence_root = (root / "ai/evidence").resolve()
    paths = {}
    for field, sha_field in (
        ("result_path", "result_sha256"),
        ("prior_plan_path", "prior_plan_sha256"),
        ("validation_receipt_path", "validation_receipt_sha256"),
        ("aggregate_metrics_path", "aggregate_metrics_sha256"),
    ):
        path = (root / adoption[field]).resolve()
        if not path.is_relative_to(evidence_root) or not path.is_file():
            raise BenchmarkPlanError(f"adopted evidence reference is missing or unsafe: {field}")
        if field != "prior_plan_path" and sha256_file(path) != adoption[sha_field]:
            raise BenchmarkPlanError(f"adopted evidence reference changed: {field}")
        paths[field] = path
    prior_plan = load_benchmark_plan(paths["prior_plan_path"])
    if prior_plan["plan_sha256"] != adoption["prior_plan_sha256"]:
        raise BenchmarkPlanError("adopted prior plan identity mismatch")
    old_entry = get_plan_entry(prior_plan, adoption["prior_entry_id"])
    new_entry = get_plan_entry(plan, adoption["entry_id"])
    if (not _same_schedule_entry_except_source_scoped_id(old_entry, new_entry)
            or digest(old_entry) != adoption["prior_entry_sha256"]):
        raise BenchmarkPlanError(
            "adopted scenario, method, or frozen evaluation identity differs from current plan"
        )
    if (prior_plan.get("config_sha256") != plan.get("config_sha256")
            or prior_plan.get("checkpoints") != plan.get("checkpoints")
            or prior_plan.get("runtime_plugin") != plan.get("runtime_plugin")
            or prior_plan.get("policy_runtime_profile") != plan.get("policy_runtime_profile")):
        raise BenchmarkPlanError("adopted result prior runtime configuration differs from current plan")
    prior_source = prior_plan.get("source_identity", {})
    if digest(prior_source) != adoption["prior_source_identity_sha256"]:
        raise BenchmarkPlanError("adopted prior source identity changed")
    changes = _source_file_changes(prior_source, plan.get("source_identity", {}))
    if changes != adoption["source_changes"]:
        raise BenchmarkPlanError("adopted source change allowlist differs from the frozen plan")
    result = _json(paths["result_path"])
    normalized_source = dict(result.get("source_identity", {}))
    normalized_prior = dict(prior_source)
    normalized_source.pop("captured_monotonic_ns", None)
    normalized_prior.pop("captured_monotonic_ns", None)
    if (sha256_file(paths["result_path"]) != adoption["result_sha256"]
            or result.get("benchmark_plan_sha256") != prior_plan["plan_sha256"]
            or result.get("benchmark_entry_id") != adoption["prior_entry_id"]
            or normalized_source != normalized_prior):
        raise BenchmarkPlanError("adopted result identity differs from its prior frozen plan")
    receipt = _json(paths["validation_receipt_path"])
    run_receipts = receipt.get("runs", [])
    if (len(run_receipts) != 1
            or run_receipts[0].get("benchmark_entry_id") != adoption["prior_entry_id"]
            or run_receipts[0].get("evidence_sha256") != adoption["evidence_sha256"]
            or run_receipts[0].get("outcome") != adoption["outcome"]
            or run_receipts[0].get("run_directory") != str(paths["result_path"].parent)):
        raise BenchmarkPlanError("adopted validation receipt does not match its frozen descriptor")
    for name, expected_sha in adoption["evidence_sha256"].items():
        path = paths["result_path"].parent / name
        if not path.is_file() or sha256_file(path) != expected_sha:
            raise BenchmarkPlanError(f"adopted raw evidence changed: {name}")
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger
    ledger = read_attempt_ledger(
        paths["prior_plan_path"].parent / "attempts.jsonl", prior_plan["plan_sha256"]
    )
    state = ledger["states"].get(adoption["prior_entry_id"])
    if (not state or not state["finished"]
            or state["finish"].get("event_sha256") != adoption["prior_finish_event_sha256"]
            or state["finish"].get("payload", {}).get("result_json_sha256") != adoption["result_sha256"]):
        raise BenchmarkPlanError("adopted prior ledger finish event changed")


# The archived pytest invocation and JUnit receipt identify this exact synthetic
# result. Bind the exclusion to both its repo-relative path and immutable bytes.
_ARCHIVED_SYNTHETIC_RESULTS = {
    "ai/evidence/benchmark_adoption_compatibility_20261210/pytest_tmp/"
    "test_supersedable_prelaunch_fa0/ai/evidence/prior_plan/attempts/"
    "001-ppo-open-held_out_test-00-00/result.json":
        "a1b904676244a947da1fba248b443e610755332cac30511c81309dba696a9434",
}


def _describe_historical_failure(
    path: Path, root: Path, disposition_plan: dict | None = None,
    disposition_plan_path: Path | None = None,
) -> dict:
    """Bind a preserved failed prior attempt without claiming it is reusable."""
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger

    root = root.resolve()
    evidence_root = (root / "ai/evidence").resolve()
    source = path.resolve(strict=True)
    if not source.is_relative_to(evidence_root):
        raise BenchmarkPlanError("historical failure evidence must remain under ai/evidence")
    if source.name == "result.json":
        run_dir = source.parent
        plan_dir = source.parents[2]
        entry_id = run_dir.name
        evidence_kind = "failed_result"
    elif source.parent.name == "launcher_logs" and source.suffix == ".log":
        plan_dir = source.parent.parent
        entry_id = source.stem
        evidence_kind = "failed_launcher_log"
    else:
        raise BenchmarkPlanError("historical failure must be a result.json or launcher log")
    plan_path = plan_dir / "benchmark_plan.json"
    prior_plan = load_benchmark_plan(plan_path)
    if prior_plan.get("workspace_root") != str(root):
        raise BenchmarkPlanError("historical failure belongs to a different workspace")
    entry = get_plan_entry(prior_plan, entry_id)
    ledger_path = plan_dir / "attempts.jsonl"
    ledger = read_attempt_ledger(ledger_path, prior_plan["plan_sha256"])
    state = ledger["states"].get(entry_id)
    if not state or not state.get("started") or not state.get("finished") or state.get("adopted"):
        raise BenchmarkPlanError("historical failure lacks one complete non-adopted attempt")
    finish = state["finish"]
    payload = finish.get("payload", {})
    if payload.get("result_status") != "FAIL":
        raise BenchmarkPlanError("historical prior attempt is not classified as failed")
    source_sha = sha256_file(source)
    if evidence_kind == "failed_result":
        if (source != (plan_dir / "attempts" / entry_id / "result.json").resolve()
                or payload.get("result_json_sha256") != source_sha):
            raise BenchmarkPlanError("historical failed result does not match its ledger finish")
    elif payload.get("launcher_log_sha256") != source_sha:
        raise BenchmarkPlanError("historical failed launcher log does not match its ledger finish")
    prior_descriptors = []
    evidence_relative = source.relative_to(root).as_posix()
    for reference_plan in (prior_plan, disposition_plan):
        if reference_plan is None:
            continue
        for key in ("superseded_prelaunch_failures", "superseded_runtime_failures"):
            for descriptor in reference_plan.get(key, []):
                descriptor_path = descriptor.get("launcher_log_path", descriptor.get("result_path"))
                if descriptor_path == evidence_relative:
                    prior_descriptors.append(descriptor)
    if len(prior_descriptors) > 1:
        raise BenchmarkPlanError("historical failure has conflicting prior dispositions")
    failure_descriptor = prior_descriptors[0] if prior_descriptors else None
    classification = (
        failure_descriptor.get("classification") if failure_descriptor else payload.get("reason")
    ) or "failed_attempt"
    return {
        "evidence_kind": evidence_kind,
        "evidence_path": source.relative_to(root).as_posix(),
        "evidence_sha256": source_sha,
        "prior_plan_path": plan_path.relative_to(root).as_posix(),
        "prior_plan_sha256": prior_plan["plan_sha256"],
        "attempts_path": ledger_path.relative_to(root).as_posix(),
        "entry_id": entry_id,
        "scenario_id": entry["scenario_id"],
        "method": entry["method"],
        "classification": classification,
        "prior_failure_descriptor_sha256": digest(failure_descriptor) if failure_descriptor else None,
        "prior_disposition_plan_path": (
            disposition_plan_path.resolve().relative_to(root).as_posix()
            if failure_descriptor and disposition_plan is not None and disposition_plan_path is not None
            and failure_descriptor not in prior_plan.get("superseded_prelaunch_failures", [])
            and failure_descriptor not in prior_plan.get("superseded_runtime_failures", [])
            else None
        ),
        "prior_disposition_plan_sha256": (
            disposition_plan["plan_sha256"]
            if failure_descriptor and disposition_plan is not None and disposition_plan_path is not None
            and failure_descriptor not in prior_plan.get("superseded_prelaunch_failures", [])
            and failure_descriptor not in prior_plan.get("superseded_runtime_failures", [])
            else None
        ),
        "classification_source": "prior_plan_disposition" if failure_descriptor else "attempt_ledger_finish",
        "attempt_start_event_sha256": state["start"]["event_sha256"],
        "attempt_finish_event_sha256": finish["event_sha256"],
        "result_status": payload.get("result_status"),
        "runner_result_status": payload.get("runner_result_status"),
        "outcome": payload.get("outcome"),
    }


def _describe_revalidated_historical_result(
    result_path: Path, root: Path, disposition_plan: dict, disposition_plan_path: Path,
    current_entries: list[dict],
) -> dict:
    root = root.resolve()
    result = result_path.resolve(strict=True)
    if not result.is_relative_to((root / "ai/evidence").resolve()) or result.name != "result.json":
        raise BenchmarkPlanError("historical completed result must remain under ai/evidence")
    relative = result.relative_to(root).as_posix()
    result_sha = sha256_file(result)
    matches = [row for row in disposition_plan.get("adopted_prior_results", [])
               if row.get("result_path") == relative and row.get("result_sha256") == result_sha]
    if len(matches) != 1 or matches[0].get("result_provenance") not in {
        "completed_prior_attempt_revalidated", "offline_revalidated_prior_attempt",
    }:
        raise BenchmarkPlanError("historical result lacks one prior raw-evidence revalidation record")
    adoption = matches[0]
    _validate_adopted_reference(disposition_plan, root, adoption)
    previous_entry = get_plan_entry(disposition_plan, adoption["entry_id"])
    current_matches = [row for row in current_entries
                       if row["scenario_id"] == previous_entry["scenario_id"]
                       and row["method"] == previous_entry["method"]]
    if (len(current_matches) != 1
            or not _same_schedule_entry_except_source_scoped_id(previous_entry, current_matches[0])):
        raise BenchmarkPlanError("historical result does not match the current scenario/checkpoint roster")
    return {
        "result_path": relative,
        "result_sha256": result_sha,
        "scenario_id": previous_entry["scenario_id"],
        "method": previous_entry["method"],
        "outcome": adoption["outcome"],
        "prior_entry_id": adoption["prior_entry_id"],
        "disposition_plan_path": disposition_plan_path.resolve().relative_to(root).as_posix(),
        "disposition_plan_sha256": disposition_plan["plan_sha256"],
        "adoption_descriptor_sha256": digest(adoption),
        "disposition": "historical_only_rerun_under_patched_amcl_runtime",
    }


def _existing_heldout(
    root: Path, ids: set[str], excluded_paths: set[Path] | None = None,
) -> list[str]:
    found = []
    excluded = {path.resolve() for path in (excluded_paths or set())}
    for path in (root / "ai/evidence").rglob("result.json"):
        try:
            contents = path.read_bytes()
            result = json.loads(contents.decode("utf-8"))
        except (OSError, json.JSONDecodeError, UnicodeDecodeError):
            continue
        if not isinstance(result, dict):
            continue
        if result.get("scenario_id") not in ids and result.get("split") != "held_out_test":
            continue
        if path.resolve() in excluded:
            continue
        relative = path.relative_to(root).as_posix()
        fixture_hash = _ARCHIVED_SYNTHETIC_RESULTS.get(relative)
        if fixture_hash is not None and hashlib.sha256(contents).hexdigest() == fixture_hash:
            continue
        found.append(relative)
    return found


def _prior_attempts_without_results(root: Path, ids: set[str], excluded_logs: set[Path]) -> list[str]:
    """Find attempts recorded by a frozen plan that have no episode result to scan."""
    from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger

    evidence = root / "ai/evidence"
    found = []
    for ledger_path in sorted(evidence.rglob("attempts.jsonl")):
        plan_path = ledger_path.with_name("benchmark_plan.json")
        if not plan_path.is_file():
            continue
        # Synthetic artifacts copied from another workspace are not this
        # workspace's runtime ledger. Actual local plans must validate.
        if _json(plan_path).get("workspace_root") != str(root):
            continue
        plan = load_benchmark_plan(plan_path)
        matching = {
            entry["entry_id"] for entry in plan["entries"] if entry.get("scenario_id") in ids
        }
        if not matching:
            continue
        ledger = read_attempt_ledger(ledger_path, plan["plan_sha256"])
        for entry_id in sorted(matching & ledger["states"].keys()):
            state = ledger["states"][entry_id]
            if not state["started"]:
                continue
            result_path = ledger_path.parent / "attempts" / entry_id / "result.json"
            if result_path.is_file():
                try:
                    result = _json(result_path)
                except BenchmarkPlanError:
                    result = {}
                if result.get("scenario_id") in ids or result.get("split") == "held_out_test":
                    continue
            log_path = ledger_path.parent / "launcher_logs" / f"{entry_id}.log"
            if log_path.resolve() not in excluded_logs:
                found.append(f"{ledger_path.relative_to(root).as_posix()}#{entry_id}")
    return found


def build_schedule_entries(
    rows: list[dict],
    checkpoints: dict,
    nav2_sha: str | None,
    map_image_sha_by_layout: dict[str, str] | None = None,
    *,
    entry_identity_sha256: str | None = None,
    methods: tuple[str, ...] = METHODS,
) -> list[dict]:
    if methods not in (METHODS, POLICY_METHODS, MATCHED_METHODS):
        raise BenchmarkPlanError("schedule methods must be the common or policy-only cohort")
    if methods == POLICY_METHODS and (
        nav2_sha is not None
        or set(checkpoints) != set(POLICY_METHODS)
        or any(
            not isinstance(checkpoints[method].get("sha256"), str)
            or re.fullmatch(r"[0-9a-f]{64}", checkpoints[method]["sha256"]) is None
            for method in POLICY_METHODS
        )
    ):
        raise BenchmarkPlanError("policy-only schedules require both checkpoint hashes and no Nav2 hash")
    if entry_identity_sha256 is None:
        # Preserve the original call shape while namespacing direct builds by the
        # immutable inputs available to this function.
        entry_identity_sha256 = digest({
            "scenario_rows": rows,
            "checkpoints": checkpoints,
            "nav2_params_sha256": nav2_sha,
            "map_image_sha256_by_layout": map_image_sha_by_layout or {},
        })
    if (not isinstance(entry_identity_sha256, str)
            or re.fullmatch(r"[0-9a-f]{64}", entry_identity_sha256) is None):
        raise BenchmarkPlanError("entry identity must be a lowercase SHA-256 digest")
    entry_identity_sha256 = _schedule_namespace(entry_identity_sha256, methods)
    entries = []
    for i, scenario in enumerate(rows, 1):
        rotation = int(digest(scenario)[:8], 16) % len(methods)
        order = methods[rotation:] + methods[:rotation]
        for method in order:
            entries.append({"entry_id":f"{entry_identity_sha256}-{i:03d}-{method}-{scenario['scenario_id']}","sequence":len(entries)+1,
                "split":"held_out_test","scenario_id":scenario["scenario_id"],"scenario_sha256":digest(scenario),
                "category":scenario["category"],"layout_id":scenario["layout_id"],"scenario_seed":scenario.get("scenario_seed"),
                "world_sha256":scenario["world_sha256"],"map_yaml_sha256":scenario["map_yaml_sha256"],
                "map_image_sha256":(map_image_sha_by_layout or {}).get(scenario["layout_id"],scenario.get("map_image_sha256")),"method":method,
                "max_simulation_duration_s":scenario["timeout_sim_s"],
                "checkpoint_sha256":checkpoints[method]["sha256"] if method in checkpoints else None,
                "method_config_sha256":checkpoints[method]["sha256"] if method in checkpoints else nav2_sha})
    return entries

def _entry_namespace(config_hashes: dict, source_identity: dict, checkpoints: dict) -> str:
    return digest({
        "config_sha256": config_hashes,
        "source_identity": {
            key: source_identity[key]
            for key in (
                "git_head",
                "working_tree_source_sha256",
                "dirty_patch_sha256",
                "source_status_sha256",
                "tracked_patch_sha256",
            )
        },
        "checkpoint_sha256": {
            method: item["sha256"] for method, item in sorted(checkpoints.items())
        },
    })


def prepare_navigation_benchmark_plan(
    workspace_root: Path,
    output_dir: Path,
    watchdog_plugin: Path,
    *,
    supersede_prelaunch_failures: list[Path] | None = None,
    supersede_runtime_failures: list[Path] | None = None,
    adopt_verified_results: list[tuple[Path, Path]] | None = None,
    historical_prior_results: list[Path] | None = None,
    historical_prior_failures: list[Path] | None = None,
    historical_disposition_plan_path: Path | None = None,
    config_paths: dict[str,str] | None = None,
    freeze_verification_path: str | Path | None = None,
) -> dict:
    root=workspace_root.resolve(); out=output_dir.resolve()
    if out.exists(): raise BenchmarkPlanError(f"output directory already exists: {out}")
    if not out.is_relative_to((root/"ai/evidence").resolve()): raise BenchmarkPlanError("plan must be under ai/evidence")
    checked=_verify_config(
        root, watchdog_plugin, config_paths=config_paths,
        freeze_verification_path=freeze_verification_path,
    )
    amcl_runtime = None
    requirements_ref = checked["paths"].get("lifecycle_requirements")
    if requirements_ref is not None:
        try:
            from robot_aplus_rl.nav2_runtime_dependencies import verify_amcl_overlay_manifest
            amcl_runtime = verify_amcl_overlay_manifest(Path(requirements_ref))
        except Exception as exc:
            raise BenchmarkPlanError(f"AMCL overlay source/runtime pin is invalid: {exc}") from exc
    superseded=[verify_supersedable_prelaunch_failure(path,root)
                for path in (supersede_prelaunch_failures or [])]
    if len({row.get("result_path") or row.get("launcher_log_path") for row in superseded})!=len(superseded):
        raise BenchmarkPlanError("the same prelaunch failure was supplied more than once")
    runtime_failures = [
        verify_supersedable_runtime_failure(path, root)
        for path in (supersede_runtime_failures or [])
    ]
    if len({row["result_path"] for row in runtime_failures}) != len(runtime_failures):
        raise BenchmarkPlanError("the same runtime failure was supplied more than once")
    manifest_doc=checked["manifest"]
    layouts_by_id={row["layout_id"]:row for row in manifest_doc["layouts"]}
    map_image_sha_by_layout={key:value["map_image_sha256"] for key,value in layouts_by_id.items()}
    source_identity = checked["source_identity"]
    entry_identity_sha256 = _entry_namespace(checked["hashes"], source_identity, checked["checkpoints"])
    methods = checked["methods"]
    entries=build_schedule_entries(
        checked["held"],
        checked["checkpoints"],
        checked["hashes"]["nav2_params"] if methods in (METHODS, MATCHED_METHODS) else None,
        map_image_sha_by_layout,
        entry_identity_sha256=entry_identity_sha256,
        methods=methods,
    )
    _validate_schedule_pairs(entries, checked["held"], methods=methods)
    entry_identity_sha256 = _schedule_namespace(entry_identity_sha256, methods)
    for failure in runtime_failures:
        matches = [
            candidate for candidate in entries
            if candidate["scenario_id"] == failure["scenario_id"]
            and candidate["method"] == failure["method"]
        ]
        if len(matches) != 1:
            raise BenchmarkPlanError("runtime failure does not match one current schedule entry")
        prior_plan = load_benchmark_plan(root / failure["prior_plan_path"])
        prior_entry = get_plan_entry(prior_plan, failure["entry_id"])
        if (prior_plan.get("config_sha256") != checked["hashes"]
                or prior_plan.get("checkpoints") != checked["checkpoints"]
                or prior_plan.get("runtime_plugin", {}).get("sha256")
                    != checked["hashes"].get("watchdog_plugin")
                or prior_plan.get("policy_runtime_profile")
                    != checked.get("policy_runtime_profile")
                or not _same_schedule_entry_except_source_scoped_id(prior_entry, matches[0])):
            raise BenchmarkPlanError("runtime failure evaluation identity differs from the current plan")
        failure["source_changes"] = _source_file_changes(
            prior_plan.get("source_identity", {}), source_identity
        )
    adopted=[]
    for result_path,receipt_path in (adopt_verified_results or []):
        result_doc=_json(Path(result_path))
        method=result_doc.get("navigation_method")
        if method is None:
            policy=result_doc.get("policy")
            method=policy.get("algorithm") if isinstance(policy,dict) else policy
        matches=[entry for entry in entries
                 if entry["scenario_id"]==result_doc.get("scenario_id")
                 and entry["method"]==str(method).lower()]
        if len(matches)!=1:
            raise BenchmarkPlanError("adopted result does not match exactly one current schedule entry")
        adopted.append(verify_revalidated_heldout_result(
            Path(result_path),Path(receipt_path),root,checked,matches[0]))
    if len({row["entry_id"] for row in adopted})!=len(adopted):
        raise BenchmarkPlanError("the same current schedule entry was adopted more than once")
    historical_results = []
    if historical_prior_results:
        if historical_disposition_plan_path is None:
            raise BenchmarkPlanError("historical results require their existing revalidation plan")
        disposition_path = historical_disposition_plan_path.resolve(strict=True)
        disposition_plan = load_benchmark_plan(disposition_path)
        if disposition_plan.get("workspace_root") != str(root):
            raise BenchmarkPlanError("historical-result disposition plan belongs to another workspace")
        historical_results = [
            _describe_revalidated_historical_result(
                path, root, disposition_plan, disposition_path, entries
            ) for path in historical_prior_results
        ]
        if (len({row["result_path"] for row in historical_results}) != len(historical_results)
                or len({(row["scenario_id"], row["method"]) for row in historical_results})
                != len(historical_results)):
            raise BenchmarkPlanError("historical completed-result roster contains duplicates")
    elif historical_disposition_plan_path is not None and not historical_prior_failures:
        raise BenchmarkPlanError("historical disposition plan was supplied without historical evidence")
    failure_disposition_plan = None
    if historical_prior_failures and historical_disposition_plan_path is not None:
        failure_disposition_path = historical_disposition_plan_path.resolve(strict=True)
        failure_disposition_plan = load_benchmark_plan(failure_disposition_path)
        if failure_disposition_plan.get("workspace_root") != str(root):
            raise BenchmarkPlanError("historical-failure disposition plan belongs to another workspace")
    historical_failures = [
        _describe_historical_failure(
            path, root, failure_disposition_plan,
            historical_disposition_plan_path if failure_disposition_plan else None,
        ) for path in (historical_prior_failures or [])
    ]
    failure_evidence = [row["evidence_path"] for row in historical_failures]
    if len(set(failure_evidence)) != len(failure_evidence):
        raise BenchmarkPlanError("the same historical failure evidence was supplied more than once")
    excluded={(root/row["result_path"]).resolve()
              for row in superseded if isinstance(row.get("result_path"), str)}
    excluded.update((root/row["result_path"]).resolve() for row in runtime_failures)
    excluded.update((root/row["result_path"]).resolve() for row in adopted)
    excluded.update((root/row["result_path"]).resolve() for row in historical_results)
    excluded.update((root/row["evidence_path"]).resolve() for row in historical_failures
                    if row["evidence_kind"] == "failed_result")
    held_ids = {row["scenario_id"] for row in checked["held"]}
    excluded_logs = {
        (root / row["launcher_log_path"]).resolve()
        for row in superseded if isinstance(row.get("launcher_log_path"), str)
    }
    excluded_logs.update((root / row["evidence_path"]).resolve() for row in historical_failures
                         if row["evidence_kind"] == "failed_launcher_log")
    prior = _existing_heldout(root, held_ids, excluded)
    prior.extend(_prior_attempts_without_results(root, held_ids, excluded_logs))
    if prior:
        raise BenchmarkPlanError(f"held-out attempts already exist; cannot claim a fresh plan: {prior[:5]}")
    env_version="unavailable"
    try:
        cp=subprocess.run(["gz","sim","--version"],text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=5,check=False)
        env_version=cp.stdout.strip()[-500:] or f"exit={cp.returncode}"
    except (OSError,subprocess.TimeoutExpired) as exc: env_version=f"unavailable:{type(exc).__name__}"
    boot=Path("/proc/sys/kernel/random/boot_id")
    profile = checked.get("policy_runtime_profile", {})
    body={"schema_version":2,
        **({"policy_runtime_profile": profile} if profile else {}),
        "plan_status":"immutable_one_attempt_per_scenario_method_with_verified_prior_adoptions",
        "created_utc":datetime.now(timezone.utc).isoformat(),"workspace_root":str(root),
        "protocol_status":checked["protocol"]["protocol_status"],
        "official_capstone_acceptance_specification":"unverified",
        "motion_authorization":checked["protocol"]["motion_authorization"],
        "config_paths":checked["paths"],"config_sha256":checked["hashes"],
        "manifest_status":checked["manifest"].get("manifest_status"),
        "manifest_sha256":checked["hashes"]["scenario_manifest"],
        "held_out_test_scenario_list_sha256":checked["protocol"]["benchmark"]["held_out_test_scenario_list_sha256"],
        "freeze_verification":{"path":checked["freeze_path"],"sha256":checked["hashes"]["freeze_verification"],
            "result":checked["freeze"].get("result"),"scenario_count":checked["freeze"].get("scenario_count"),
            "world_count":checked["freeze"].get("world_count"),"scenario_identity_sha256":checked["freeze"].get("scenario_identity_sha256"),
            "previous_model_physical_equivalence":checked["freeze"].get("previous_model_physical_equivalence")},
        "source_identity":checked["source_identity"],"runtime_plugin":{"path":checked["plugin"],"sha256":checked["hashes"]["watchdog_plugin"]},
        "amcl_runtime":amcl_runtime,
        "checkpoints":checked["checkpoints"],"runtime_environment":{"python":platform.python_version(),"platform":platform.platform(),
            "ros_distro":os.environ.get("ROS_DISTRO","unset"),"rmw_implementation":os.environ.get("RMW_IMPLEMENTATION","default"),
            "ros_domain_id_at_plan_creation":os.environ.get("ROS_DOMAIN_ID","unset"),"gazebo_version":env_version,
            "boot_id_at_plan_creation":boot.read_text().strip() if boot.is_file() else "unavailable"},
        "acceptance_limits":{"watchdog_timeout_s":0.3,"emergency_stop_wall_s":0.85,"episode_timeout_sim_s":120.0,
            "linear_cap_mps":0.07,"angular_cap_radps":0.15,"goal_tolerance_m":0.25,"goal_hold_sim_s":1.0},
        "scenario_counts":{"held_out_test":len(checked["held"]),"validation":checked["validation_count"],"by_category":checked["category_counts"],
            "unique_worlds":30,"unique_worlds_by_category":checked["world_counts"]},
        **({"methods": list(methods)} if methods != METHODS else {}),
        "previous_held_out_attempt_count":len(adopted),
        "adopted_prior_results":adopted,
        "historical_prior_results":historical_results,
        "historical_prior_result_count":len(historical_results),
        "historical_prior_failures":historical_failures,
        "historical_prior_failure_count":len(historical_failures),
        "historical_disposition_plan_path": (
            historical_disposition_plan_path.resolve().relative_to(root).as_posix()
            if historical_disposition_plan_path is not None else None
        ),
        "historical_disposition_plan_sha256": (
            disposition_plan["plan_sha256"] if historical_prior_results else
            failure_disposition_plan["plan_sha256"] if failure_disposition_plan else None
        ),
        "superseded_prelaunch_failure_count":len(superseded),
        "superseded_prelaunch_failures":superseded,
        "superseded_runtime_failures":runtime_failures,
        "superseded_runtime_failure_count":len(runtime_failures),
        "entry_identity_sha256":entry_identity_sha256,
        "entries":entries,"schedule_sha256":digest(entries)}
    body["plan_sha256"]=digest(body); out.mkdir(parents=True,mode=0o700)
    with (out/"benchmark_plan.json").open("x",encoding="utf-8") as f:
        json.dump(body,f,indent=2,sort_keys=True);f.write("\n");f.flush();os.fsync(f.fileno())
    receipt={"result":"PASS","plan_sha256":body["plan_sha256"],"manifest_sha256":body["manifest_sha256"],
        "schedule_sha256":body["schedule_sha256"],"config_sha256":body["config_sha256"],
        "held_out_scenario_count":len(checked["held"]),"episode_entry_count":len(entries),
        "prior_held_out_attempt_count":len(adopted),"adopted_prior_result_count":len(adopted),
        "superseded_prelaunch_failure_count":len(superseded),
        "superseded_runtime_failure_count":len(runtime_failures),
        "historical_prior_result_count":len(historical_results),
        "historical_prior_failure_count":len(historical_failures),
        "coverage":body["scenario_counts"],"official_capstone_acceptance_specification":"unverified",
        "motion_authorization":"user-authorized Gazebo only, per safety gate","output_directory":str(out)}
    with (out/"freeze_receipt.json").open("x",encoding="utf-8") as f:
        json.dump(receipt,f,indent=2,sort_keys=True);f.write("\n");f.flush();os.fsync(f.fileno())
    if adopted:
        from robot_aplus_rl.navigation_benchmark_ledger import append_attempt_event
        ledger_path=out/"attempts.jsonl"
        for adoption in adopted:
            append_attempt_event(
                ledger_path,body["plan_sha256"],adoption["entry_id"],
                "evidence_adopted",adoption,
            )
    return body

def load_benchmark_plan(path:Path)->dict:
    plan=_json(path); recorded=plan.get("plan_sha256"); body={k:v for k,v in plan.items() if k!="plan_sha256"}
    if recorded!=digest(body): raise BenchmarkPlanError("plan SHA-256 mismatch")
    entries=plan.get("entries")
    if not isinstance(entries,list) or not entries or len({e.get("entry_id") for e in entries})!=len(entries):
        raise BenchmarkPlanError("plan schedule is empty, malformed, or duplicated")
    entry_identity_sha256 = plan.get("entry_identity_sha256")
    if entry_identity_sha256 is not None:
        if (not isinstance(entry_identity_sha256, str)
                or re.fullmatch(r"[0-9a-f]{64}", entry_identity_sha256) is None
                or any(not entry.get("entry_id", "").startswith(entry_identity_sha256 + "-")
                       for entry in entries)):
            raise BenchmarkPlanError("plan entry identity does not match its schedule IDs")
    if plan.get("methods") is not None:
        if plan["methods"] not in (list(POLICY_METHODS), list(MATCHED_METHODS)):
            raise BenchmarkPlanError("invalid explicit benchmark method set")
        scenarios = [{"scenario_id": scenario_id}
                     for scenario_id in dict.fromkeys(entry.get("scenario_id") for entry in entries)]
        _validate_schedule_pairs(entries, scenarios, methods=tuple(plan["methods"]))
    if plan.get("schedule_sha256")!=digest(entries): raise BenchmarkPlanError("schedule SHA-256 mismatch")
    return plan

def _validate_policy_schedule_against_frozen_inputs(plan: dict, benchmark: dict) -> None:
    configs = plan["config_paths"]
    manifest_path = Path(configs["scenario_manifest"])
    if benchmark.get("scenario_manifest_sha256") != plan["config_sha256"]["scenario_manifest"]:
        raise BenchmarkPlanError("frozen manifest does not match the policy benchmark protocol")
    manifest = _yaml(manifest_path)
    held = [row for row in manifest["scenarios"] if row["split"] == "held_out_test"]
    protocol_counts = _heldout_protocol_counts(benchmark.get("held_out_test", {}))
    _validate_split_counts(held, protocol_counts, "held-out")
    if (digest(held) != benchmark.get("held_out_test_scenario_list_sha256")
            or digest(held) != plan.get("held_out_test_scenario_list_sha256")):
        raise BenchmarkPlanError("policy schedule roster differs from the frozen held-out list")
    image_by_layout = {row["layout_id"]: row["map_image_sha256"] for row in manifest["layouts"]}
    namespace = _entry_namespace(plan["config_sha256"], plan["source_identity"], plan["checkpoints"])
    methods = tuple(plan["methods"])
    expected = build_schedule_entries(
        held, plan["checkpoints"], plan["config_sha256"].get("nav2_params"), image_by_layout,
        entry_identity_sha256=namespace, methods=methods,
    )
    if plan["entries"] != expected or plan.get("entry_identity_sha256") != _schedule_namespace(namespace, methods):
        raise BenchmarkPlanError("policy schedule differs from the frozen manifest and checkpoint identities")


def validate_plan_current(plan:dict,workspace_root:Path,*,compare_source:bool=True)->None:
    root=workspace_root.resolve()
    if str(root)!=plan.get("workspace_root"): raise BenchmarkPlanError("plan belongs to another workspace")
    for key,value in plan.get("config_paths",{}).items():
        p=Path(value).resolve()
        if not p.is_file() or sha256_file(p)!=plan.get("config_sha256",{}).get(key): raise BenchmarkPlanError(f"frozen config changed: {key}")
    protocol_path = plan.get("config_paths", {}).get("protocol")
    if protocol_path is not None:
        benchmark = _yaml(Path(protocol_path)).get("benchmark", {})
        expected_profile = _policy_runtime_profile(benchmark)
        actual_profile = plan.get("policy_runtime_profile", {})
        if digest(expected_profile) != digest(actual_profile):
            raise BenchmarkPlanError("plan policy runtime profile differs from the frozen protocol")
        if actual_profile:
            frozen_lifecycle_requirements(plan, root)
        if benchmark.get("methods") is not None or plan.get("methods") is not None:
            methods = _protocol_methods(benchmark)
            explicit_methods = list(methods) if methods != METHODS else None
            if plan.get("methods") != explicit_methods:
                raise BenchmarkPlanError("plan methods differ from the frozen protocol")
            if methods == MATCHED_METHODS:
                if actual_profile != QUALIFIED_C2_POLICY_RUNTIME_PROFILE or set(plan["checkpoints"]) != {"sac"}:
                    raise BenchmarkPlanError("invalid matched profile")
                validate_matched_controller(_yaml(Path(plan["config_paths"]["nav2_params"])), root)
                _validate_policy_schedule_against_frozen_inputs(plan, benchmark)
            if methods == POLICY_METHODS:
                if plan.get("policy_runtime_profile") != QUALIFIED_C2_POLICY_RUNTIME_PROFILE:
                    raise BenchmarkPlanError("PPO/SAC plan does not bind the exact C1-qualified runtime profile")
                localization_path = plan.get("config_paths", {}).get("localization_params")
                expected_localization_path = _repo_file(root, benchmark.get("localization_params"))
                expected_localization_sha = benchmark.get("localization_params_sha256")
                if (localization_path != str(expected_localization_path)
                        or plan.get("config_sha256", {}).get("localization_params") != expected_localization_sha
                        or sha256_file(expected_localization_path) != expected_localization_sha):
                    raise BenchmarkPlanError("PPO/SAC plan localization profile differs from its frozen protocol")
                provenance = benchmark.get("localization_profile_provenance", {})
                source_ref = provenance.get("source_config")
                expected_source_path = _repo_file(root, source_ref) if isinstance(source_ref, str) else None
                source_sha = provenance.get("source_config_sha256")
                if (expected_source_path is None
                        or plan.get("config_paths", {}).get("localization_source_params") != str(expected_source_path)
                        or plan.get("config_sha256", {}).get("localization_source_params") != source_sha
                        or sha256_file(expected_source_path) != source_sha):
                    raise BenchmarkPlanError("PPO/SAC plan C1 localization source differs from its frozen protocol")
                _validate_policy_schedule_against_frozen_inputs(plan, benchmark)
    elif plan.get("methods") is not None or "policy_runtime_profile" in plan:
        raise BenchmarkPlanError("explicit benchmark methods and runtime profiles require a frozen protocol")
    freeze=Path(plan.get("freeze_verification",{}).get("path","")).resolve()
    if (not freeze.is_file()
            or sha256_file(freeze)!=plan.get("config_sha256",{}).get("freeze_verification")):
        raise BenchmarkPlanError("runtime freeze verification changed")
    plugin=Path(plan["runtime_plugin"]["path"]).resolve()
    if not plugin.is_file() or sha256_file(plugin)!=plan["runtime_plugin"]["sha256"]: raise BenchmarkPlanError("watchdog plugin changed")
    for name,item in plan.get("checkpoints",{}).items():
        p=Path(item["path"]).resolve()
        if not p.is_file() or sha256_file(p)!=item["sha256"]: raise BenchmarkPlanError(f"checkpoint changed: {name}")
    for prior in plan.get("superseded_prelaunch_failures",[]):
        evidence_key = "launcher_log_path" if "launcher_log_path" in prior else "result_path"
        sha_key = "launcher_log_sha256" if evidence_key == "launcher_log_path" else "result_sha256"
        prior_path=(root/prior[evidence_key]).resolve()
        if not prior_path.is_file() or sha256_file(prior_path)!=prior.get(sha_key):
            raise BenchmarkPlanError("superseded prelaunch failure evidence changed")
        verified=verify_supersedable_prelaunch_failure(prior_path,root)
        if verified!=prior:
            raise BenchmarkPlanError("superseded prelaunch failure verification changed")
    for failure in plan.get("superseded_runtime_failures", []):
        result_path = (root / failure.get("result_path", "")).resolve()
        verified = verify_supersedable_runtime_failure(result_path, root)
        prior_plan = load_benchmark_plan(root / failure.get("prior_plan_path", ""))
        verified["source_changes"] = _source_file_changes(
            prior_plan.get("source_identity", {}), plan.get("source_identity", {})
        )
        if verified != failure:
            raise BenchmarkPlanError("superseded runtime failure evidence changed")
        matches = [
            entry for entry in plan.get("entries", [])
            if entry.get("scenario_id") == failure.get("scenario_id")
            and entry.get("method") == failure.get("method")
        ]
        prior_entry = get_plan_entry(prior_plan, failure["entry_id"])
        if (len(matches) != 1
                or not _same_schedule_entry_except_source_scoped_id(prior_entry, matches[0])):
            raise BenchmarkPlanError("superseded runtime failure no longer matches its replacement entry")
    if plan.get("amcl_runtime") is not None:
        requirements = frozen_lifecycle_requirements(plan, root)
        from robot_aplus_rl.nav2_runtime_dependencies import verify_amcl_overlay_manifest
        current_amcl_runtime = verify_amcl_overlay_manifest(requirements)
        if current_amcl_runtime != plan["amcl_runtime"]:
            raise BenchmarkPlanError("pinned AMCL source/runtime identity changed")
    historical_results = plan.get("historical_prior_results", [])
    if not isinstance(historical_results, list):
        raise BenchmarkPlanError("historical_prior_results must be a list")
    if historical_results:
        disposition_paths = {row.get("disposition_plan_path") for row in historical_results
                             if isinstance(row, dict)}
        if len(disposition_paths) != 1:
            raise BenchmarkPlanError("historical results must share one disposition plan")
        disposition_path = (root / next(iter(disposition_paths))).resolve()
        if not disposition_path.is_file():
            raise BenchmarkPlanError("historical result disposition plan is missing")
        disposition_plan = load_benchmark_plan(disposition_path)
        if any(row.get("disposition_plan_sha256") != disposition_plan["plan_sha256"]
               for row in historical_results):
            raise BenchmarkPlanError("historical result disposition plan hash changed")
        if (plan.get("historical_disposition_plan_path") != next(iter(disposition_paths))
                or plan.get("historical_disposition_plan_sha256") != disposition_plan["plan_sha256"]):
            raise BenchmarkPlanError("historical disposition plan identity differs")
        for row in historical_results:
            recomputed = _describe_revalidated_historical_result(
                root / row["result_path"], root, disposition_plan, disposition_path,
                plan.get("entries", []),
            )
            if recomputed != row:
                raise BenchmarkPlanError("historical result evidence disposition changed")
    historical_failures = plan.get("historical_prior_failures", [])
    if not isinstance(historical_failures, list):
        raise BenchmarkPlanError("historical_prior_failures must be a list")
    failure_disposition_plan = None
    failure_disposition_path = plan.get("historical_disposition_plan_path")
    if any(row.get("prior_disposition_plan_path") for row in historical_failures):
        if not isinstance(failure_disposition_path, str):
            raise BenchmarkPlanError("historical failure disposition plan path is missing")
        path = (root / failure_disposition_path).resolve()
        failure_disposition_plan = load_benchmark_plan(path)
        if (failure_disposition_plan["plan_sha256"]
                != plan.get("historical_disposition_plan_sha256")):
            raise BenchmarkPlanError("historical failure disposition plan hash changed")
    for row in historical_failures:
        if not isinstance(row, dict):
            raise BenchmarkPlanError("historical failure descriptor is malformed")
        recomputed = _describe_historical_failure(
            root / row.get("evidence_path", ""), root, failure_disposition_plan,
            (root / failure_disposition_path) if failure_disposition_plan else None,
        )
        if recomputed != row:
            raise BenchmarkPlanError("historical failure evidence changed")
    if (plan.get("historical_prior_result_count", len(historical_results)) != len(historical_results)
            or plan.get("historical_prior_failure_count", len(historical_failures)) != len(historical_failures)):
        raise BenchmarkPlanError("historical evidence counts differ from their recorded descriptors")
    if compare_source:
        current=_source_identity(root); frozen=plan["source_identity"]
        keys=("git_head","working_tree_source_sha256","dirty_patch_sha256","source_status_sha256","tracked_patch_sha256")
        if any(current.get(k)!=frozen.get(k) for k in keys): raise BenchmarkPlanError("runtime source identity changed since freeze")
    adoptions=plan.get("adopted_prior_results",[])
    if not isinstance(adoptions,list):
        raise BenchmarkPlanError("plan adopted_prior_results is malformed")
    for adoption in adoptions:
        if not isinstance(adoption,dict):
            raise BenchmarkPlanError("plan adopted prior result is malformed")
        _validate_adopted_reference(plan,root,adoption)

def validate_runtime_nav2_params(nav2_params_file:Path,plan:dict)->None:
    """Bind each episode to its frozen AMCL-only or full Nav2 parameter file."""
    policy_only = plan.get("methods") == list(POLICY_METHODS)
    config_key = "localization_params" if policy_only else "nav2_params"
    expected_value = plan.get("config_paths", {}).get(config_key)
    if not isinstance(expected_value, str) or not expected_value:
        raise BenchmarkPlanError(f"held-out run lacks frozen {config_key}")
    expected=Path(expected_value).resolve()
    actual=nav2_params_file.resolve()
    if actual!=expected:
        description = "AMCL localization" if policy_only else "Nav2 localization/controller"
        raise BenchmarkPlanError(f"held-out run {description} parameters differ from the frozen plan")

def get_plan_entry(plan:dict,entry_id:str)->dict:
    matches=[e for e in plan["entries"] if e.get("entry_id")==entry_id]
    if len(matches)!=1: raise BenchmarkPlanError(f"entry must exist exactly once: {entry_id}")
    return matches[0]

def validate_complete_coverage(plan:dict,records:list[dict])->None:
    expected={e["entry_id"]:e for e in plan["entries"]}; actual={}
    for row in records:
        eid=row.get("benchmark_entry_id")
        if eid not in expected: raise BenchmarkPlanError(f"unexpected entry in results: {eid}")
        if eid in actual: raise BenchmarkPlanError(f"duplicate entry in results: {eid}")
        exp=expected[eid]; method=row.get("navigation_method")
        if method is None:
            policy=row.get("policy"); method=policy.get("algorithm") if isinstance(policy,dict) else policy
        if row.get("scenario_id")!=exp["scenario_id"] or str(method).lower()!=exp["method"]:
            raise BenchmarkPlanError(f"scenario/method mismatch for {eid}")
        actual[eid]=row
    missing=set(expected)-set(actual)
    if missing: raise BenchmarkPlanError(f"held-out coverage missing {len(missing)} entries; first: {sorted(missing)[:5]}")


# Legacy public alias retained for recorded verification scripts.
prepare_stage_c_benchmark_plan = prepare_navigation_benchmark_plan
