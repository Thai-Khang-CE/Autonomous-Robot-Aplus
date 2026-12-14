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
release = document("fault_release.json")
recovery_start = document("fault_recovery_start.json")
recovery_window = document("fault_recovery_window.json")
assert release["downstream_stop_latched"] is True
assert release["fault_wall"] == fault["wall"] == stop["fault_wall"]
assert release["worker_resume_boundary_wall"] >= stop["independent_abort_latched_wall"]
assert release["worker_resume_signal_sent_wall"] >= release["worker_resume_boundary_wall"]
assert recovery_start["worker_resume_boundary_wall"] == release["worker_resume_boundary_wall"]
assert recovery_start["worker_resume_signal_sent_wall"] == release["worker_resume_signal_sent_wall"]
assert recovery_start["input_recovered_wall"] >= release["worker_resume_signal_sent_wall"]
assert recovery_start["clock_epoch"] == run["clock_epoch"]
assert recovery_window["outcome"] == "observed"
assert recovery_window["required_sim_dwell_s"] == 0.2
assert recovery_window["ground_truth_samples"] >= 4
assert recovery_window["odometry_samples"] >= 4
assert recovery_window["ground_truth_sim_span_s"] >= 0.2
assert recovery_window["odometry_sim_span_s"] >= 0.2
assert recovery_window["ground_truth_states"] == ["emergency_stop"]
assert recovery_window["wheel_targets_all_zero"]
assert recovery_window["final_nonzero_command_count"] == 0
assert recovery_window["clock_epoch"] == run["clock_epoch"]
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
assert fault["wall"] <= stop["supervisor_zero_decision_wall"] <= stop["zero_observed_ros_wall"]
assert max(stop["zero_observed_ros_wall"], stop["confirmed_stopped_gazebo_wall"],
           stop["confirmed_stopped_odom_wall"]) < stop["independent_abort_latched_wall"]
assert transport["process_profile_matches"] and not transport["dds_shm_mappings"]
assert owner["supervisor_pid"] == identity["pid"]
publisher, = owner["ros_cmd_vel"]
assert publisher["gid"] == identity["gid"] and publisher["node"] == "command_safety_supervisor"

abort = rows("external_abort.jsonl")
ready = document("external_abort_ready.json")
schedule = document("external_abort_schedule.json")
reply, = [r for r in abort if r["event"] == "stop_request_return"]
call, = [r for r in abort if r["event"] == "stop_request_call"]
warmup, = [r for r in abort if r["event"] == "warmup_request_return"]
assert warmup["success"] and not warmup["response_data"] and ready["warmup_success"]
assert ready["transport"] == "gazebo_native" and call["valid_schedule"]
assert reply["success"] and reply["response_data"]
assert reply["event_id"] == call["event_id"] == schedule["event_id"]
assert reply["deadline_ns"] == call["deadline_ns"] == schedule["deadline_ns"]
assert call["monotonic_ns"] <= reply["requested_ns"] <= reply["completed_ns"]
assert 0 <= stop["independent_abort_latched_wall"] - schedule["deadline_ns"]/1e9 <= .85
assert all(r["boot_id"] == identity["boot"] == ready["boot_id"] for r in abort)
assert all(r["pid"] == ready["pid"] and r["clock"] == "CLOCK_MONOTONIC" for r in abort)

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
plugin = document("loaded_plugin_identity.json")
watchdog_identity = plugin["process_identity"]
watchdog_summary = document("watchdog.jsonl.summary.json")
assert all(r["boot_id"] == identity["boot"] for r in pub_records)
assert all(r["pid"] == identity["pid"] for r in pub_records
           if r["event"] != "downstream_status")
assert all(r["pid"] == watchdog_identity["pid"] for r in pub_records
           if r["event"] == "downstream_status")
assert watchdog_identity["pid"] == watchdog_summary["pid"]
assert watchdog_summary["boot_id"] == identity["boot"]
assert plugin["ready_event"]["pid"] == watchdog_identity["pid"]
assert plugin["ready_event"]["boot_id"] == identity["boot"]
assert plugin["expected_library_sha256"] == plugin["mapped_library_sha256"]
import hashlib
plugin_library = Path(plugin["mapped_library_path"])
assert hashlib.sha256(plugin_library.read_bytes()).hexdigest() == plugin["mapped_library_sha256"]
run_config = document("run_config.json")
fixture = run_config["fixture_fingerprint"]
repo = Path("/home/nvviet05/robot_aplus_ws/repo")
source_paths = {
    "verify_policy_navigation.py": "ai/scripts/verify_policy_navigation.py",
    "ros_policy_worker.py": "ai/src/robot_aplus_rl/ros_policy_worker.py",
    "ros_policy_inputs.py": "ai/src/robot_aplus_rl/ros_policy_inputs.py",
    "ros_command_supervisor.py": "ai/src/robot_aplus_rl/ros_command_supervisor.py",
    "diagnostic_ptrace.py": "ai/src/robot_aplus_rl/diagnostic_ptrace.py",
    "ros_shutdown.py": "ai/src/robot_aplus_rl/ros_shutdown.py",
    "policy_trace.py": "ai/src/robot_aplus_rl/policy_trace.py",
    "gz_clock_topology_monitor.py": "ai/src/robot_aplus_rl/gz_clock_topology_monitor.py",
    "record_gazebo_clock.py": "ai/scripts/record_gazebo_clock.py",
    "simulation.launch.py": "src/robot_aplus_simulation/launch/simulation.launch.py",
    "simulation.urdf.xacro": "src/robot_aplus_simulation/urdf/simulation.urdf.xacro",
    "motion_safety_fixture.sdf": "src/robot_aplus_simulation/worlds/motion_safety_fixture.sdf",
    "bridge.yaml": "src/robot_aplus_simulation/config/bridge.yaml",
    "bridge_policy_command.yaml": "src/robot_aplus_simulation/config/bridge_policy_command.yaml",
    "bridge_policy_feedback.yaml": "src/robot_aplus_simulation/config/bridge_policy_feedback.yaml",
    "supervisor_fastdds_loopback.xml": "src/robot_aplus_simulation/config/supervisor_fastdds_loopback.xml",
}
source_fingerprints = {}
for key, relative_path in source_paths.items():
    observed = hashlib.sha256((repo / relative_path).read_bytes()).hexdigest()
    assert fixture[key] == observed, f"current source fingerprint mismatch: {relative_path}"
    source_fingerprints[key] = observed
bridge_binary = Path("/home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge/lib/ros_gz_bridge/parameter_bridge")
assert hashlib.sha256(bridge_binary.read_bytes()).hexdigest() == fixture["parameter_bridge"]
assert hashlib.sha256(plugin_library.with_name("libfixture_shutdown.so").read_bytes()).hexdigest() == fixture["libfixture_shutdown.so"]
assert fixture["libcommand_watchdog.so"] == plugin["mapped_library_sha256"]
for name,relative in (("independent_gazebo_abort.py","ai/scripts/independent_gazebo_abort.py"),
                      ("independent_abort.py","ai/src/robot_aplus_rl/independent_abort.py")):
    assert fixture[name] == hashlib.sha256((repo/relative).read_bytes()).hexdigest()
server_entries = [r for r in watchdog if r["event"] == "estop_service_enter"
                  and reply["requested_ns"] <= r["monotonic_ns"] <= reply["completed_ns"]]
server_returns = [r for r in watchdog if r["event"] == "estop_service_return"
                  and reply["requested_ns"] <= r["monotonic_ns"] <= reply["completed_ns"]]
assert len(server_entries) == len(server_returns) == 1
assert server_entries[0]["state"] == "request_stop" and server_returns[0]["state"] == "latched"
assert server_entries[0]["monotonic_ns"] <= server_returns[0]["monotonic_ns"]
assert [r["sequence"] for r in watchdog] == list(range(1,len(watchdog)+1))
calls = {r["sequence"] for r in pub_records if r["event"] == "cmd_vel_publish_call"}
returns = {r["sequence"] for r in pub_records if r["event"] == "cmd_vel_publish_return"}
assert calls == returns == set(range(1,max(calls)+1))

assert run["checkpoint_sha256"] == run_config["checkpoint_sha256"]
checkpoint = Path(run_config["checkpoint"])
assert hashlib.sha256(checkpoint.read_bytes()).hexdigest() == run["checkpoint_sha256"]
provenance = next(r for r in pub_records if r["event"] == "runtime_source_provenance")
assert provenance["supervisor_source_sha256"] == fixture["ros_command_supervisor.py"]
assert provenance["shutdown_helper_sha256"] == fixture["ros_shutdown.py"]
assert provenance["diagnostic_ptrace_source_sha256"] == fixture["diagnostic_ptrace.py"]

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
                  "fallback_latch_after_fault_s": stop["independent_abort_latched_wall"] - fault["wall"],
                  "source_fingerprints": source_fingerprints,
                  "watchdog_library_sha256": plugin["mapped_library_sha256"]}, indent=2))
