#!/usr/bin/env python3
"""Offline re-analysis of a preserved bounded PPO run; does not alter result.json."""
import csv
import json
from pathlib import Path
import sys

REPO = Path("/home/nvviet05/robot_aplus_ws/repo")
RUN = Path(__file__).resolve().parent
sys.path.insert(0, str(REPO / "ai/scripts"))
sys.path.insert(0, str(REPO / "ai/src"))
from robot_aplus_rl.bounded_motion import downstream_zero_latches_by_deadline
from verify_policy_navigation import (
    ANGULAR_STOP_ROTATION, ANGULAR_STOP_SPEED, DWELL, STOP_DISTANCE,
    STOP_SPEED, STOP_TIME, verify_stopping,
)

def jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line]

def csvrows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))

original = json.loads((RUN / "result.json").read_text())
deadline = json.loads((RUN / "policy_command_deadline.json").read_text())
if original["result"] != "FAIL":
    raise RuntimeError("expected source run to remain FAIL")
if original["boot_id"] != deadline["boot_id"]:
    raise RuntimeError("boot IDs differ")
trigger = deadline["deadline_monotonic_ns"] / 1e9
ground = csvrows(RUN / "gazebo_trajectory.csv")
odom = csvrows(RUN / "odometry_samples.csv")
commands = csvrows(RUN / "final_commands.csv")
supervisor = jsonl(RUN / "supervisor.jsonl")
watchdog = jsonl(RUN / "watchdog.jsonl")
for rows in (supervisor, watchdog):
    if {row["boot_id"] for row in rows if "monotonic_ns" in row} != {original["boot_id"]}:
        raise RuntimeError("trace boot ID mismatch")
if any(row["wheel_targets_zero"].lower() not in {"true", "false"} for row in ground):
    raise RuntimeError("invalid wheel target boolean")
samples = [(float(r["source_wall"]), r["wheel_targets_zero"].lower() == "true") for r in ground]
if not downstream_zero_latches_by_deadline(samples, trigger_wall_s=trigger, max_latency_s=STOP_TIME):
    raise RuntimeError("downstream target failed latch deadline or reactivated")
truth = [(float(r["sim_time_s"]), float(r["source_wall"]), float(r["x"]), float(r["y"]),
          r["state"], r["wheel_targets_zero"].lower() == "true", float(r["yaw"])) for r in ground]
odom_rows = [(float(r["odometry_sim_time_s"]), float(r["receipt_wall"]), float(r["x"]), float(r["y"]),
              float(r["linear_mps"]), float(r["yaw"]), float(r["angular_radps"])) for r in odom]
stopping = verify_stopping(truth, odom_rows, trigger)
nonzero_after = [r for r in commands if float(r["receipt_wall"]) >= trigger and
                 (float(r["linear_x"]) != 0.0 or float(r["angular_z"]) != 0.0)]
if nonzero_after:
    raise RuntimeError("nonzero final command found after terminal trigger")
post_ground = [r for r in ground if float(r["source_wall"]) >= trigger]
first_nonzero = next(r for r in post_ground if r["wheel_targets_zero"].lower() == "false")
first_zero = next(r for r in post_ground if r["wheel_targets_zero"].lower() == "true")
detected = next(r for r in supervisor if r.get("event") == "stop_request_detected")
zero_return = next(r for r in supervisor if r.get("event") == "cmd_vel_publish_return" and
                   r.get("linear_x") == 0.0 and r.get("angular_z") == 0.0 and
                   r["monotonic_ns"] / 1e9 >= trigger)
receive = next(r for r in watchdog if r.get("event") == "command_receive" and
               r["monotonic_ns"] / 1e9 >= trigger)
refresh = next(r for r in watchdog if r.get("event") == "lease_refresh" and
               r["monotonic_ns"] >= receive["monotonic_ns"])
def near(rows, low=-0.01, high=0.04):
    return [{"offset_s": r["monotonic_ns"] / 1e9 - trigger, **r} for r in rows
            if "monotonic_ns" in r and low <= r["monotonic_ns"] / 1e9 - trigger <= high]
analysis = {
    "analysis_result": "OFFLINE_STOP_REANALYSIS_PASS",
    "original_run_result": "FAIL_PRESERVED",
    "original_failure_reason": original.get("reason"),
    "interpretation": "The original assertion rejected a transient downstream nonzero target sample before command propagation completed. Offline replay of the existing unchanged physical stopping verifier passes. This does not relabel the original run; corrected-harness Gazebo integration remains unverified.",
    "run": {"scenario_id": original["scenario_id"], "boot_id": original["boot_id"],
            "clock": "CLOCK_MONOTONIC", "epoch": int(ground[0]["epoch"]),
            "deadline_wall_s": trigger, "active_window_s": deadline["duration_limit_s"]},
    "unchanged_limits": {"stop_time_s": STOP_TIME, "dwell_sim_s": DWELL,
                         "linear_speed_mps": STOP_SPEED, "angular_speed_radps": ANGULAR_STOP_SPEED,
                         "residual_distance_m": STOP_DISTANCE,
                         "residual_rotation_rad": ANGULAR_STOP_ROTATION},
    "timeline": {
        "post_trigger_nonzero_gazebo_target_sample_count": sum(
            r["wheel_targets_zero"].lower() == "false" for r in post_ground
        ),
        "first_nonzero_gazebo_target_source_after_trigger_s": float(first_nonzero["source_wall"]) - trigger,
        "first_nonzero_gazebo_target_receipt_after_trigger_s": float(first_nonzero["receipt_wall"]) - trigger,
        "first_zero_gazebo_target_source_after_trigger_s": float(first_zero["source_wall"]) - trigger,
        "supervisor_stop_detection_after_trigger_s": detected["monotonic_ns"] / 1e9 - trigger,
        "supervisor_zero_publish_return_after_trigger_s": zero_return["monotonic_ns"] / 1e9 - trigger,
        "watchdog_receive_after_trigger_s": receive["monotonic_ns"] / 1e9 - trigger,
        "watchdog_refresh_after_receive_s": (refresh["monotonic_ns"] - receive["monotonic_ns"]) / 1e9,
        "post_trigger_nonzero_final_command_count": len(nonzero_after),
        "gazebo_samples": len(ground), "odometry_samples": len(odom),
        "final_command_samples": len(commands)},
    "stopping_verifier": stopping,
    "supervisor_events_near_trigger": near(supervisor),
    "watchdog_events_near_trigger": near(watchdog),
    "correlation_limit": "Supervisor and watchdog CLOCK_MONOTONIC stamps share the run boot ID. Twist has no message ID; timing/order supports interval attribution, not exact per-message matching.",
    "source_artifacts_preserved": ["result.json", "failure_event.json", "gazebo_trajectory.csv",
        "odometry_samples.csv", "final_commands.csv", "supervisor.jsonl", "watchdog.jsonl",
        "watchdog_status.csv"],
}
output = RUN / "offline_stop_reanalysis.json"
output.write_text(json.dumps(analysis, indent=2) + "\n", encoding="utf-8")
print(json.dumps({"analysis": analysis["analysis_result"],
                  "original": analysis["original_run_result"],
                  "timeline": analysis["timeline"],
                  "stopping_verifier": stopping}, indent=2))
