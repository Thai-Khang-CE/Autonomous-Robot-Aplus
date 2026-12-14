"""Fail closed on incomplete moving-stop evidence before another motion run."""
import csv
import json
import re
import sys
from pathlib import Path

directory = Path(sys.argv[1])


def document(name):
    return json.loads((directory / name).read_text())


def rows(name):
    return [json.loads(line) for line in (directory / name).read_text().splitlines()]


run = document("result.json")
arm = document("arm.json")
stop = document("fault_timeline.json")
fault = document("fault.json")
recovery = document("fault_recovery.json")
expected_reason = {"timeout": "stale_command", "sensor_loss": "stale_feedback"}[run["phase"]]
identity = document("supervisor_identity.json")
transport = document("supervisor_transport.json")
owner = document("owner_at_gate.json")
assert int((directory / "probe_exit.txt").read_text()) == 0
assert run["pass"] and arm["success"]
assert 0 < run["policy_active_wall_s"] <= 0.8
assert max(run["stop_gazebo_wall_s"], run["stop_odom_wall_s"]) <= 0.85
assert fault["signal"] == "SIGSTOP" and fault["expected_reason"] == expected_reason
assert fault["wall"] == stop["fault_wall"] == run["fault_wall"]
assert run["accepted_nonzero_count"] and run["first_motion_wall"] < stop["fault_wall"]
assert stop["reason"] == expected_reason
assert fault["wall"] <= fault["suspension_observed_wall"] < stop["supervisor_zero_decision_wall"]
assert stop["independent_abort_latched_wall"] <= recovery["resume_wall"]
assert recovery["resume_wall"] <= recovery["input_recovered_wall"] <= recovery["observed_wall"]
assert recovery["ground_pose_samples"] >= 4 and recovery["odom_samples"] >= 4
assert recovery["zero_commands"] >= 1
assert run["policy_active_wall_s"] + max(run["stop_gazebo_wall_s"], run["stop_odom_wall_s"]) <= 0.80
assert fault["wall"] <= stop["supervisor_zero_decision_wall"] <= stop["zero_observed_ros_wall"]
assert max(stop["zero_observed_ros_wall"], stop["confirmed_stopped_gazebo_wall"],
           stop["confirmed_stopped_odom_wall"]) < stop["independent_abort_latched_wall"]
assert transport["process_profile_matches"] and not transport["dds_shm_mappings"]
assert owner["supervisor_pid"] == identity["pid"]
publisher, = owner["ros_cmd_vel"]
assert publisher["gid"] == identity["gid"] and publisher["node"] == "command_safety_supervisor"
assert "data: true" in (directory / "external_abort.log").read_text()
pub_records = rows("supervisor.jsonl")
watchdog = rows("watchdog.jsonl")
assert all(r["boot_id"] == identity["boot"] for r in pub_records + watchdog)
assert len([r for r in pub_records if r["event"] == "arm_transition" and r["accepted"]]) == 1
assert len([r for r in pub_records if r["event"] == "arm_transition"]) == 1
assert not any(r["event"] in ("watchdog_expired", "simulator_stalled") for r in watchdog)
assert not any(r["event"] == "stop_request_received" and
               r["monotonic_ns"] / 1e9 < stop["independent_abort_latched_wall"] for r in watchdog)
age = max(r["command_age_ms"] for r in watchdog if r["event"] == "command_receive")
assert age < 300.0
supervisor_summary = document("supervisor.jsonl.summary.json")
watchdog_summary = document("watchdog.jsonl.summary.json")
assert supervisor_summary["completed"] and supervisor_summary["dropped"] == 0
assert supervisor_summary["written"] == len(pub_records) and supervisor_summary["error"] is None
assert all(r["pid"] == identity["pid"] for r in pub_records)
if run["algorithm"]:
    worker = document("worker_identity.json")
    worker_trace = rows("worker.jsonl")
    worker_summary = document("worker.jsonl.summary.json")
    assert worker["pid"] != identity["pid"] and worker["boot"] == identity["boot"]
    assert worker_trace and all(r["pid"] == worker["pid"] and r["boot_id"] == worker["boot"]
                                for r in worker_trace)
    assert worker_summary["pid"] == worker["pid"] and worker_summary["completed"]
    assert worker_summary["written"] == len(worker_trace) and worker_summary["dropped"] == 0
    assert worker_summary["error"] is None
assert watchdog_summary["writer_joined"] and watchdog_summary["dropped"] == 0
assert watchdog_summary["written_through_sequence"] == watchdog[-1]["sequence"]
with (directory / "accepted_commands.csv").open() as f:
    final = list(csv.DictReader(f))
assert all(float(r["vx"]) == float(r["yaw_rate"]) == 0
           for r in final if float(r["receipt_wall"]) >= stop["zero_observed_ros_wall"])
lifecycle = rows("launch.log.lifecycle.jsonl")
assert lifecycle[-1]["event"] == "cleanup_complete" and not lifecycle[-1]["members"]
assert lifecycle[-1]["returncode"] == 0
assert sum(r["event"] == "fixture_server_exited" for r in lifecycle) == 1
assert not any(r.get("signal") == "SIGKILL" or r["event"].endswith("_failed") for r in lifecycle)
launch = (directory / "launch.log").read_text()
assert launch.count("fixture_shutdown stop on update thread") == 1
assert re.search(r"\[gz-1\]: process has finished cleanly", launch)
assert "process has died" not in launch
print(json.dumps({"pass": True, "phase": run["phase"], "algorithm": run["algorithm"],
                  "peak_watchdog_command_age_ms": age,
                  "gazebo_stop_s": run["stop_gazebo_wall_s"],
                  "odometry_stop_s": run["stop_odom_wall_s"],
                  "motion_window_s": run["policy_active_wall_s"],
                  "nonzero_final": run["accepted_nonzero_count"],
                  "initial_goal_distance_m": run["initial_goal_distance_m"],
                  "final_goal_distance_m": run["final_goal_distance_m"],
                  "goal_reached": run["goal_reached"],
                  "stop_reason": expected_reason,
                  "fallback_latch_after_fault_s": stop["independent_abort_latched_wall"] - fault["wall"]}, indent=2))
