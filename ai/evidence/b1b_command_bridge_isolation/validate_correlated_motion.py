"""Fail closed on incomplete moving-stop evidence before another motion run."""
import csv
import json
import re
import sys
from pathlib import Path

from verify_policy_navigation import verify_stop_output

directory = Path(sys.argv[1])


def document(name):
    return json.loads((directory / name).read_text())


def rows(name):
    return [json.loads(line) for line in (directory / name).read_text().splitlines()]


run = document("result.json")
arm = document("arm.json")
stop = document("event_timeline.json")
identity = document("supervisor_identity.json")
transport = document("supervisor_transport.json")
owner = document("owner_at_gate.json")
assert int((directory / "probe_exit.txt").read_text()) == 0
assert run["pass"] and arm["success"]
assert 0 < run["policy_active_wall_s"] <= 0.8
assert max(run["stop_gazebo_wall_s"], run["stop_odom_wall_s"]) <= 0.85
assert stop["trigger_monotonic_wall"] <= stop["downstream_received_wall"]
assert stop["trigger_monotonic_wall"] <= stop["supervisor_detected_wall"] <= stop["zero_published_wall"]
assert run["accepted_nonzero_count"] and run["first_motion_wall"] < stop["trigger_monotonic_wall"]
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
assert sum(r["event"] == "stop_request_received" and r["state"] == stop["event_id"]
           for r in watchdog) == 1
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
received = [(float(row["receipt_wall"]), float(row["vx"]), float(row["yaw_rate"]))
            for row in final]
observed_zero = verify_stop_output(
    pub_records, received, stop["trigger_monotonic_wall"],
    stop["supervisor_detected_wall"], stop["zero_published_wall"],
)
assert observed_zero == stop["zero_observed_ros_wall"]
matched_stop, = [row for row in watchdog if row["event"] == "stop_request_received"
                 and row["state"] == stop["event_id"]]
assert not any(row["event"] == "lease_refresh" and row["sequence"] > matched_stop["sequence"]
               for row in watchdog)
calls = {row["sequence"] for row in pub_records if row["event"] == "cmd_vel_publish_call"}
returns = {row["sequence"] for row in pub_records if row["event"] == "cmd_vel_publish_return"}
assert calls == returns == set(range(1, max(calls) + 1))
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
                  "goal_reached": run["goal_reached"]}, indent=2))
