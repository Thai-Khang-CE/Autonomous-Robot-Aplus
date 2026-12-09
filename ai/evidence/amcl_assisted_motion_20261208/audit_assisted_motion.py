"""Check complete raw validation-world evidence before the next bounded run."""
import argparse
import csv
import hashlib
import json
import re
from pathlib import Path
import sys
import time

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory", type=Path)
parser.add_argument("--require-zero", action="store_true")
parser.add_argument("--baseline", type=Path)
args = parser.parse_args()
d = args.directory.resolve()
root = Path(__file__).resolve().parents[3]
read = lambda name: json.loads((d / name).read_text())
trace = lambda name: [json.loads(line) for line in (d / name).read_text().splitlines()]
result = read("result.json")
assert result["result"] == "PASS"
assert int((d.parent / (d.name + ".exit_code.txt")).read_text()) == 0
identity = read("supervisor_identity.json")
owner, = result["ros_final_publishers"]
assert owner["gid"] == identity["gid"] and owner["node"] == "command_safety_supervisor"
assert identity["pid"] == result["supervisor_process"]["pid"]
assert identity["start_ticks"] == result["supervisor_process"]["start_ticks"]
assert result["arm"]["supervisor_accepted"] and result["arm"]["gazebo_accepted"]
assert result["external_abort"]["returncode"] == 0
watchdog, supervisor = trace("watchdog.jsonl"), trace("supervisor.jsonl")
assert {r["clock"] for r in watchdog} == {"CLOCK_MONOTONIC"}
# Python's existing trace schema has no clock field. Validate its source and
# interpreter instead of inventing a field or inferring from the timestamp value.
provenance, = [r for r in supervisor if r["event"] == "runtime_source_provenance"]
assert Path(provenance["interpreter"]).resolve() == Path(sys.executable).resolve()
# The global diagnostic maximum includes the intentionally disarmed startup
# window. It is not the authorization interval. Preserve it and prove every
# over-age observation predates supervisor startup; never relax runtime age.
supervisor_start_s = provenance["monotonic_ns"] / 1e9
status_rows = list(csv.DictReader((d/"watchdog_status.csv").open()))
source_ages_before, source_ages_after = [], []
for row in status_rows:
    fields = dict(token.split("=",1) for token in row["status"].split()[1:])
    receipt_s = float(row["receipt_wall"])
    age_ms = (receipt_s-float(fields["wall"]))*1000
    assert age_ms >= -.002
    if receipt_s < supervisor_start_s:
        assert fields["wheel_targets_zero"] == "true"
        assert row["status"].split()[0] in {"awaiting_command","zero_only"}
        source_ages_before.append(age_ms)
    else:
        assert age_ms <= 300, (receipt_s,age_ms)
        source_ages_after.append(age_ms)
readiness_rows = list(csv.DictReader((d/"readiness_timeline.csv").open()))
readiness_ages_after = [float(row["watchdog_source_age_ms"]) for row in readiness_rows
                        if float(row["monotonic_wall_s"]) >= supervisor_start_s
                        and row["watchdog_source_age_ms"]]
assert source_ages_after and max(source_ages_after) <= 300
assert not readiness_ages_after or max(readiness_ages_after) <= 300
phase_age_evidence = {
    "global_source_age_ms_preserved":result["max_watchdog_status_source_age_observed_ms"],
    "supervisor_start_monotonic_s":supervisor_start_s,
    "pre_supervisor_max_receipt_age_ms":max(source_ages_before,default=0),
    "post_supervisor_max_receipt_age_ms":max(source_ages_after),
    "post_supervisor_max_readiness_age_ms":max(readiness_ages_after,default=0),
    "pre_supervisor_states_zero_and_unarmed":True,
    "post_supervisor_limit_ms_unchanged":300,
}
assert provenance["supervisor_source_sha256"] == hashlib.sha256(
    (root / "ai/src/robot_aplus_rl/ros_command_supervisor.py").read_bytes()).hexdigest()
clock_info = time.get_clock_info("monotonic")
assert clock_info.implementation == "clock_gettime(CLOCK_MONOTONIC)"
assert clock_info.monotonic and not clock_info.adjustable
assert {r["boot_id"] for r in watchdog + supervisor} == {identity["boot"]}
assert not any(r["event"] == "watchdog_expired" for r in watchdog)
assert any(r["event"] == "estop_request" for r in watchdog)
assert [r["sequence"] for r in watchdog] == list(range(1, len(watchdog) + 1))
assert sum(r["event"] == "arm_transition" for r in supervisor) == 1
assert all(r["accepted"] for r in supervisor if r["event"] == "arm_transition")
for name in ("supervisor.jsonl.summary.json", "watchdog.jsonl.summary.json"):
    summary = read(name)
    assert summary["dropped"] == 0 and summary["boot_id"] == identity["boot"]
pub_summary, gz_summary = read("supervisor.jsonl.summary.json"), read("watchdog.jsonl.summary.json")
assert pub_summary["completed"] and pub_summary["error"] is None
assert pub_summary["written"] == len(supervisor)
assert gz_summary["writer_joined"] and gz_summary["written_through_sequence"] == watchdog[-1]["sequence"]
call = {r["sequence"] for r in supervisor if r["event"] == "cmd_vel_publish_call"}
returned = {r["sequence"] for r in supervisor if r["event"] == "cmd_vel_publish_return"}
assert call == returned == set(range(1, max(call) + 1))
with (d / "final_commands.csv").open() as stream:
    final = list(csv.DictReader(stream))
with (d / "gazebo_trajectory.csv").open() as stream:
    pose = list(csv.DictReader(stream))
assert final and pose
terminal = result["motion_pulse"]["terminal_trigger_wall"]
assert all(float(r["linear_x"]) == float(r["angular_z"]) == 0
           for r in final if float(r["receipt_wall"]) >= terminal)
if args.require_zero:
    assert result["nonzero_final_command_count"] == 0
    assert all(float(r["linear_x"]) == float(r["angular_z"]) == 0 for r in final)
    assert all(r["wheel_targets_zero"] == "True" for r in pose)
    assert result["max_ground_truth_drift_m"] == result["max_ground_truth_yaw_change_rad"] == 0
else:
    assert result["nonzero_final_command_count"] > 0
    assert result["max_ground_truth_drift_m"] > 0 or result["max_ground_truth_yaw_change_rad"] > 0
    assert max(result["stop_metrics"]["stop_gazebo_wall_s"], result["stop_metrics"]["stop_odom_wall_s"]) <= .85
    pilot = result["navigation_pilot"]
    if pilot is None:
        assert 0.0 < result["motion_pulse"]["duration_s"] <= .8
    else:
        assert not pilot["included_in_benchmark"]
    if pilot is not None:
        assert result["episode"]["outcome"] in {"pilot_window_elapsed", "success", "collision"}
        assert pilot["deadline_ns"] - pilot["arm_ack_monotonic_ns"] == round(pilot["maximum_window_wall_s"]*1e9)
    policy = result["policy"]
    if policy is not None:
        assert policy["qualification_caps"] in ({"linear_mps":.07,"angular_radps":.15},
                                               {"linear_mps":.02,"angular_radps":.04})
        assert hashlib.sha256(Path(policy["checkpoint"]).read_bytes()).hexdigest() == policy["checkpoint_sha256"]
        assert policy["worker_preload"]["world_started_after_load"]
        assert policy["worker_cleanup_returncode"] == 0
sources = ("ai/scripts/verify_stage_c_navigation_prearm.py", "ai/scripts/verify_policy_navigation.py",
           "ai/scripts/independent_gazebo_abort.py", "ai/src/robot_aplus_rl/independent_abort.py",
           "ai/src/robot_aplus_rl/bounded_motion.py", "ai/src/robot_aplus_rl/ros_command_supervisor.py",
           "ai/src/robot_aplus_rl/command_supervisor.py", "ai/src/robot_aplus_rl/ros_policy_worker.py",
           "ai/src/robot_aplus_rl/ros_policy_inputs.py", "ai/src/robot_aplus_rl/command_trace.py")
sources += ("ai/src/robot_aplus_rl/control_handoff_trace.py",)
sources += ("ai/src/robot_aplus_rl/localization_monitor.py", "ai/src/robot_aplus_rl/map_localization.py",
            "src/robot_aplus_simulation/src/localization_input_monitor.cpp",
            "src/robot_aplus_simulation/launch/stage_c_nav2.launch.py",
            "ai/configs/stage_c/nav2_params.amcl_candidate.yaml")
sources += ("ai/src/robot_aplus_rl/evidence_receipt_writer.py",)
sources += ("ai/src/robot_aplus_rl/arm_handshake.py", "ai/src/robot_aplus_rl/stage_c_readiness.py")
fingerprint = {path: hashlib.sha256((root / path).read_bytes()).hexdigest() for path in sources}
fingerprint.update({relative:hashlib.sha256((root/relative).read_bytes()).hexdigest()
                    for relative in ("src/robot_aplus_simulation/urdf/simulation.urdf.xacro",
                                     "src/robot_aplus_simulation/src/fixture_shutdown.cpp",
                                     "ai/scripts/stage_c_failure_evidence.py")})
if not args.require_zero:
    baseline = args.baseline or d.parent / "zero_01"
    assert json.loads((baseline / "independent_phase_aware_audit.json").read_text())["source_fingerprints"] == fingerprint
cooperative = read("cooperative_shutdown_identity.json")
completion = read("cooperative_shutdown_completion.json")
loaded = read("loaded_plugin_identity.json")
ready = read("cooperative_shutdown.readiness.json")
pid = cooperative["server"]["pid"]
assert pid == loaded["process_identity"]["pid"] == completion["server"]["pid"]
assert cooperative["boot_id"] == completion["boot_id"] == identity["boot"]
assert ready["accepted"] and ready["native_result"]["ready"]
assert ready["native_result"]["service"] == cooperative["service"] == completion["service"]
assert ready["native_result"]["request_data"] is False
assert ready["native_result"]["response_data"] is False
assert ready["native_result"]["boot_id"] == identity["boot"]
assert completion["server_exit_observed_by_pidfd"] and completion["launch_returncode"] == 0
assert completion["started_ns"] <= completion["server_exit_ns"] <= completion["completed_ns"]
cleanup = read("simulation.cleanup.json")
assert cooperative["server"]["pgid"] == cooperative["server"]["sid"] == cleanup["group_id"]
assert cleanup["remaining_live_members"] == []
assert not cleanup["signals_sent"].get("SIGTERM") and not cleanup["signals_sent"].get("SIGKILL")
assert all(r["pid"] == pid for r in watchdog)
assert hashlib.sha256(Path(cooperative["mapped_library_paths"][0]).read_bytes()).hexdigest() == cooperative["library_sha256"]
assert hashlib.sha256(Path(loaded["mapped_library_path"]).read_bytes()).hexdigest() == loaded["mapped_library_sha256"]
launch_text = (d/"launch.log").read_text()
assert launch_text.count("fixture_shutdown stop on update thread") == 1
assert re.search(r"\[gz-1\]: process has finished cleanly \[pid " + str(pid) + r"\]",launch_text)
assert "process has died" not in launch_text
assert result["watchdog_trace_completion"]["verified"] and not result["watchdog_trace_completion"]["forced_teardown"]
audit = {"result": "PASS", "phase_age_evidence":phase_age_evidence, "zero_only": args.require_zero, "source_fingerprints": fingerprint,
         "python_trace_clock": {"implementation": clock_info.implementation,
                                "evidence": "source time.monotonic_ns, same interpreter and boot; no clock field in Python rows"},
         "final_commands": len(final), "max_lease_age_ms": max(
             r["command_age_ms"] for r in watchdog if r["event"] == "command_receive"),
         "nonzero_final": result["nonzero_final_command_count"],
         "stop_metrics": result["stop_metrics"], "goal_reached": result["goal_reached"],
         "historical_failure": "preserved, not relabelled",
         "cooperative_shutdown": {"server_pid":pid, "launch_returncode":0,
          "server_exit_wall_s":(completion["server_exit_ns"]-completion["started_ns"])/1e9,
          "total_shutdown_wall_s":(completion["completed_ns"]-completion["started_ns"])/1e9,
          "watchdog_writer_joined":True, "no_forced_signals":True}}
path = d / "independent_phase_aware_audit.json"
if path.exists():
    assert json.loads(path.read_text()) == audit
else:
    with path.open("x") as stream:
        json.dump(audit, stream, indent=2)
print(json.dumps(audit, indent=2))
