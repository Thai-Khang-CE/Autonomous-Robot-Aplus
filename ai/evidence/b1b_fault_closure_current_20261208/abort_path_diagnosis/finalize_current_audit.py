"""Audit saved evidence only; this file never starts ROS or Gazebo."""
import csv
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[3]


def document(path):
    return json.loads(path.read_text())


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def abort_timeline(directory):
    client = rows(directory / "external_abort.jsonl")
    watchdog = rows(directory / "watchdog.jsonl")
    reply, = [r for r in client if r["event"] == "stop_request_return"]
    call, = [r for r in client if r["event"] == "stop_request_call"]
    ready = document(directory / "external_abort_ready.json")
    schedule = document(directory / "external_abort_schedule.json")
    assert reply["success"] and reply["response_data"] and call["valid_schedule"]
    assert reply["deadline_ns"] == schedule["deadline_ns"]
    assert reply["event_id"] == schedule["event_id"]
    assert {r["clock"] for r in client + watchdog} == {"CLOCK_MONOTONIC"}
    assert {r["boot_id"] for r in client + watchdog} == {ready["boot_id"]}
    assert {r["pid"] for r in client} == {ready["pid"]}
    entries = [r for r in watchdog if r["event"] == "estop_service_enter"
               and reply["requested_ns"] <= r["monotonic_ns"] <= reply["completed_ns"]]
    returns = [r for r in watchdog if r["event"] == "estop_service_return"
               and reply["requested_ns"] <= r["monotonic_ns"] <= reply["completed_ns"]]
    assert len(entries) == len(returns) == 1
    assert entries[0]["state"] == "request_stop" and returns[0]["state"] == "latched"
    assert not any(r["event"] in ("watchdog_expired", "simulator_stalled") for r in watchdog)
    for receipt in directory.glob("*.log.lifecycle.jsonl"):
        lifecycle = rows(receipt)
        assert lifecycle[-1]["event"] == "cleanup_complete" and not lifecycle[-1]["members"]
        assert not any(r.get("signal") == "SIGKILL" for r in lifecycle)
    return {
        "request_to_plugin_ms": (entries[0]["monotonic_ns"] - reply["requested_ns"]) / 1e6,
        "request_round_trip_ms": (reply["completed_ns"] - reply["requested_ns"]) / 1e6,
        "deadline_to_plugin_ms": (entries[0]["monotonic_ns"] - schedule["deadline_ns"]) / 1e6,
        "plugin_handler_ms": (returns[0]["monotonic_ns"] - entries[0]["monotonic_ns"]) / 1e6,
        "association": "one callback in isolated service request interval, no message ID",
    }


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--qualification", choices=("zero_qualification", "zero_qualification_domain_checked"),
                    required=True)
args = parser.parse_args()
qualification = BASE / args.qualification
outcomes = document(qualification / "outcomes.json")
assert outcomes["passed"] == 10 and outcomes["not_run"] == 0
zeros = []
for index in range(1, 11):
    d = qualification / f"run_{index:02d}"
    strict = document(d / "strict_pass_current_validator.json")
    latch = document(d / "independent_abort_verification.json")
    assert strict["result"] == "PASS" and strict["zero"] and strict["arm"]
    assert latch["zero_only"] and latch["stop_threshold_s"] == .85
    assert latch["required_sim_dwell_s"] == .2 and 0 <= latch["deadline_to_latched_s"] <= .85
    with (d / "preflight_final_commands.csv").open() as stream:
        final = list(csv.DictReader(stream))
    assert final and all(float(r["vx"]) == float(r["yaw_rate"]) == 0 for r in final)
    zeros.append({"run": index, "max_lease_age_ms": strict["max_lease_age_ms"],
                  "status_age_ms": strict["status_age_ms"],
                  "final_zero_count": len(final), "owner_gid": strict["owner_gid"],
                  "deadline_to_latch_ms": latch["deadline_to_latched_s"] * 1000,
                  **abort_timeline(d)})
assert len({r["owner_gid"] for r in zeros}) == 10
motions = []
for name in ("moving_stop_01", "timeout_04", "sensor_loss_01"):
    d = BASE / name
    result = document(d / "result.json")
    config = document(d / "run_config.json")
    assert int((d / "probe_exit.txt").read_text()) == 0 and result["pass"]
    assert result["accepted_nonzero_count"] > 0
    assert max(result["stop_gazebo_wall_s"], result["stop_odom_wall_s"]) <= .85
    assert config["stop_time_wall_s"] == .85
    assert config["fixture_fingerprint"]["verify_policy_navigation.py"] == hashlib.sha256(
        (ROOT / "ai/scripts/verify_policy_navigation.py").read_bytes()).hexdigest()
    row = {"run": name, "result": result, "abort": abort_timeline(d)}
    if name != "moving_stop_01":
        recovery = document(d / "fault_recovery_window.json")
        assert recovery["outcome"] == "observed"
        assert min(recovery["ground_truth_sim_span_s"], recovery["odometry_sim_span_s"]) >= .2
        assert recovery["ground_truth_states"] == ["emergency_stop"]
        assert recovery["wheel_targets_all_zero"] and recovery["final_nonzero_command_count"] == 0
        assert recovery["max_ground_drift_m"] == recovery["max_ground_rotation_rad"] == 0
        row["recovery"] = recovery
    motions.append(row)
suite = ET.parse(BASE / "regression/pytest.xml").getroot().find("testsuite")
assert suite is not None and int(suite.attrib["failures"]) == int(suite.attrib["errors"]) == 0
regression = {name: document(BASE / f"regression/{name}.result.json")
              for name in ("pytest", "ros_build", "py_compile", "diff_check")}
assert all(r["exit_code"] == 0 for r in regression.values())
summary = {
    "qualification": "PASS 10/10 zero-only on current source",
    "qualification_directory": args.qualification,
    "zero_runs": zeros, "motion_runs": motions, "regression": regression,
    "pytest_tests": int(suite.attrib["tests"]),
    "historical_304_510ms_and_318_592ms_and_rclpy": "UNRESOLVED",
    "timeout_03": "FAIL preserved",
    "timeout_04_initial_validator": "FAIL preserved; probe 0, corrected offline audit 0",
    "goal_navigation_and_stage_c_benchmark": "NOT RUN in this cycle",
}
with (BASE / "current_evidence_audit.json").open("x") as stream:
    json.dump(summary, stream, indent=2)
print(json.dumps({"qualification": summary["qualification"],
                  "max_lease_age_ms": max(r["max_lease_age_ms"] for r in zeros),
                  "max_abort_deadline_to_latch_ms": max(r["deadline_to_latch_ms"] for r in zeros),
                  "zero_commands": sum(r["final_zero_count"] for r in zeros),
                  "pytest_tests": summary["pytest_tests"]}, indent=2))
