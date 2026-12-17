from __future__ import annotations
from copy import deepcopy
from pathlib import Path

import pytest
import yaml

from robot_aplus_rl.navigation_benchmark_plan import (
    BenchmarkPlanError,
    _policy_worker_timers_match_contract,
    _verify_policy_runtime_semantics,
    _validate_freeze_routes,
    _validate_split_counts,
    _check_assets,
    sha256_file,
)


ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "ai/configs/stage_c"


def documents():
    policy = yaml.safe_load((CONFIG / "policy_manifest.runtime_v5.yaml").read_text(encoding="utf-8"))
    protocol = yaml.safe_load((CONFIG / "experiment_protocol.runtime_v5.yaml").read_text(encoding="utf-8"))
    contract = yaml.safe_load((CONFIG / "runtime_contract.v5.yaml").read_text(encoding="utf-8"))
    return policy, protocol, contract


def test_versioned_policy_metadata_matches_observation_and_timer_implementation():
    policy, protocol, contract = documents()
    _verify_policy_runtime_semantics(ROOT, policy, protocol, contract)


def test_deferred_policy_tick_uses_the_same_steady_time_period():
    worker_source = (ROOT / "ai/src/robot_aplus_rl/ros_policy_worker.py").read_text(encoding="utf-8")
    deferred_timer = (
        "self._config_dt, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME)"
    )
    assert worker_source.count(deferred_timer) == 1
    assert _policy_worker_timers_match_contract(worker_source)

    altered_source = worker_source.replace(
        deferred_timer,
        "self._config_dt, self._tick, clock=Clock(clock_type=ClockType.ROS_TIME)",
    )
    assert not _policy_worker_timers_match_contract(altered_source)


@pytest.mark.parametrize(
    "section,key,value,expected_error",
    [
        ("observation_contract", "ranges", "8 minimum-sector ranges", "wide-sector minimum"),
        ("observation_contract", "angular_tie_tolerance_rad", 0.0, "tie tolerance"),
        ("timing", "policy_worker_period_s", 0.05, "timer metadata"),
        ("timing", "policy_worker_clock", "ROS_TIME", "timer metadata"),
    ],
)
def test_policy_metadata_drift_is_rejected(section, key, value, expected_error):
    policy, protocol, contract = documents()
    policy = deepcopy(policy)
    policy[section][key] = value
    with pytest.raises(BenchmarkPlanError, match=expected_error):
        _verify_policy_runtime_semantics(ROOT, policy, protocol, contract)


def test_protocol_period_drift_is_rejected():
    policy, protocol, contract = documents()
    protocol = deepcopy(protocol)
    protocol["simulation_sensor_timing"]["policy_inference_period_s"] = 0.05
    with pytest.raises(BenchmarkPlanError, match="working protocol policy period"):
        _verify_policy_runtime_semantics(ROOT, policy, protocol, contract)


def test_contract_observation_drift_is_rejected():
    policy, protocol, contract = documents()
    contract = deepcopy(contract)
    contract["policy"]["observation_contract"]["angular_tie_range_reducer"] = "average"
    with pytest.raises(BenchmarkPlanError, match="observation semantics"):
        _verify_policy_runtime_semantics(ROOT, policy, protocol, contract)


def test_validation_split_category_distribution_is_enforced():
    rows = (
        [{"scenario_id": f"open-{index}", "category": "open"} for index in range(30)]
        + [{"scenario_id": f"indoor-{index}", "category": "indoor"} for index in range(30)]
        + [{"scenario_id": f"narrow-{index}", "category": "narrow"} for index in range(30)]
    )
    assert _validate_split_counts(
        rows, {"open": 30, "indoor": 30, "narrow": 30}, "validation"
    ) == {"open": 30, "indoor": 30, "narrow": 30}

    rows[-1] = {**rows[-1], "category": "open"}
    with pytest.raises(BenchmarkPlanError, match="validation category counts"):
        _validate_split_counts(rows, {"open": 30, "indoor": 30, "narrow": 30}, "validation")


def test_frozen_routes_must_match_manifest_ids_and_reference_lengths():
    scenarios = [
        {"scenario_id": "open-validation-00", "feasible_reference_path_m": 3.125},
        {"scenario_id": "narrow-test-01", "feasible_reference_path_m": 8.75},
    ]
    routes = [
        {"scenario_id": "open-validation-00", "reference_path_m": 3.125, "result": "PASS"},
        {"scenario_id": "narrow-test-01", "reference_path_m": 8.75, "result": "PASS"},
    ]
    _validate_freeze_routes(routes, scenarios)

    wrong_id = [dict(routes[0]), dict(routes[1])]
    wrong_id[1]["scenario_id"] = "different-scenario"
    with pytest.raises(BenchmarkPlanError, match="route IDs"):
        _validate_freeze_routes(wrong_id, scenarios)

    wrong_length = [dict(routes[0]), dict(routes[1])]
    wrong_length[1]["reference_path_m"] = 8.751
    with pytest.raises(BenchmarkPlanError, match="reference length differs"):
        _validate_freeze_routes(wrong_length, scenarios)


def test_asset_validation_requires_layout_split_to_match_scenario(tmp_path):
    worlds = tmp_path / "src/robot_aplus_simulation/worlds"
    worlds.mkdir(parents=True)
    assets = {
        "worlds/test.sdf": b"world",
        "worlds/test.map.yaml": b"map",
        "worlds/test.pgm": b"image",
    }
    hashes = {}
    for relative, data in assets.items():
        path = tmp_path / "src/robot_aplus_simulation" / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        hashes[relative] = sha256_file(path)
    scenario = {
        "scenario_id": "validation-00",
        "layout_id": "layout-validation-00",
        "split": "validation",
        "world_file": "worlds/test.sdf",
        "world_sha256": hashes["worlds/test.sdf"],
        "map_yaml": "worlds/test.map.yaml",
        "map_yaml_sha256": hashes["worlds/test.map.yaml"],
        "feasible_reference_path_m": 1.0,
    }
    layout = {
        "layout_id": "layout-validation-00",
        "split": "validation",
        "world_file": scenario["world_file"],
        "world_sha256": scenario["world_sha256"],
        "map_yaml": scenario["map_yaml"],
        "map_yaml_sha256": scenario["map_yaml_sha256"],
        "map_image": "worlds/test.pgm",
        "map_image_sha256": hashes["worlds/test.pgm"],
    }
    _check_assets(tmp_path, [scenario], {layout["layout_id"]: layout})

    layout["split"] = "held_out_test"
    with pytest.raises(BenchmarkPlanError, match="layout identity"):
        _check_assets(tmp_path, [scenario], {layout["layout_id"]: layout})
