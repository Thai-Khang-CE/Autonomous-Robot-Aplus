#!/usr/bin/env python3
"""Independent, state-aware audit for bounded PPO/SAC runs; never mutates raw logs."""
from __future__ import annotations
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path("/home/nvviet05/robot_aplus_ws/repo")
sys.path.insert(0, str(ROOT / "ai/scripts"))
sys.path.insert(0, str(ROOT / "ai/src"))
from verify_policy_navigation import (
    ANGULAR_STOP_ROTATION, ANGULAR_STOP_SPEED, DWELL, STOP_DISTANCE,
    STOP_SPEED, STOP_TIME, verify_stopping,
)
from robot_aplus_rl.bounded_motion import downstream_zero_latches_by_deadline

def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))

def audit(run: Path, expected_algorithm: str) -> dict:
    result = json.loads((run / "result.json").read_text(encoding="utf-8"))
    if result.get("result") != "PASS" or result.get("navigation_method") != expected_algorithm:
        raise RuntimeError("run result or policy does not match expected bounded policy PASS")
    boot = result["boot_id"]
    trigger = float(result["motion_pulse"]["terminal_trigger_wall"])
    deadline = json.loads((run / "policy_command_deadline.json").read_text(encoding="utf-8"))
    if deadline.get("boot_id") != boot or abs(deadline["deadline_monotonic_ns"] / 1e9 - trigger) > 1e-6:
        raise RuntimeError("terminal trigger and deadline are not correlated")
    ground_rows = read_csv(run / "gazebo_trajectory.csv")
    odom_rows_raw = read_csv(run / "odometry_samples.csv")
    command_rows = read_csv(run / "final_commands.csv")
    truth = [(float(x["sim_time_s"]), float(x["source_wall"]), float(x["x"]), float(x["y"]),
              x["state"], x["wheel_targets_zero"].lower() == "true", float(x["yaw"]))
             for x in ground_rows]
    odom = [(float(x["odometry_sim_time_s"]), float(x["receipt_wall"]), float(x["x"]),
             float(x["y"]), float(x["linear_mps"]), float(x["yaw"]), float(x["angular_radps"]))
            for x in odom_rows_raw]
    stop = verify_stopping(truth, odom, trigger)
    ground_post = [x for x in ground_rows if float(x["source_wall"]) >= trigger]
    if not ground_post:
        raise RuntimeError("no Gazebo ground-truth samples after stop trigger")
    first_zero = next((x for x in ground_post if x["wheel_targets_zero"].lower() == "true"), None)
    if first_zero is None:
        raise RuntimeError("Gazebo wheel target did not latch zero after stop trigger")
    latch_wall = float(first_zero["source_wall"])
    reactivation = [x for x in ground_post if float(x["source_wall"]) >= latch_wall
                    and x["wheel_targets_zero"].lower() != "true"]
    if reactivation:
        raise RuntimeError("Gazebo wheel target reactivated after zero latch")
    if latch_wall - trigger > STOP_TIME:
        raise RuntimeError("Gazebo zero latch exceeded the unchanged stop threshold")
    nonzero_after = [x for x in command_rows if float(x["receipt_wall"]) >= trigger
                     and (float(x["linear_x"]) != 0.0 or float(x["angular_z"]) != 0.0)]
    if nonzero_after:
        raise RuntimeError("nonzero final command arrived after terminal trigger")
    owner = result["supervisor_owner"]
    publishers = result["ros_final_publishers"]
    if len(publishers) != 1 or publishers[0]["gid"] != owner["gid"]:
        raise RuntimeError("final ROS publisher ownership is not unique to supervisor")
    candidate = result["verified_candidate_endpoint"]
    if len(candidate) != 1 or candidate[0]["gid"] != result["policy"]["worker_identity"]["gid"]:
        raise RuntimeError("policy candidate endpoint does not match worker GID")
    if not result["arm"]["supervisor_accepted"] or not result["arm"]["gazebo_accepted"]:
        raise RuntimeError("explicit supervisor and downstream arm did not both succeed")
    abort_events = [json.loads(x) for x in (run / "independent_abort_events.jsonl").read_text().splitlines() if x]
    if result["external_abort"]["returncode"] != 0 or not any(
        x.get("event") == "abort_service_result" and x.get("success") is True for x in abort_events
    ):
        raise RuntimeError("independent abort service did not succeed")
    watchdog = [json.loads(x) for x in (run / "watchdog.jsonl").read_text().splitlines() if x]
    boots = {x.get("boot_id") for x in watchdog if x.get("monotonic_ns")}
    if boots != {boot}:
        raise RuntimeError("watchdog trace boot identity mismatch")
    expired = [x for x in watchdog if "expir" in x.get("event", "").lower()]
    age_rows = [x for x in watchdog if isinstance(x.get("command_age_ms"), (int, float))]
    active_ages = [float(x["command_age_ms"]) for x in age_rows if x.get("state") == "active"]
    max_active_age = max(active_ages, default=-1.0)
    latch_events = [x for x in watchdog if x.get("event") == "estop_service_return"
                    and x.get("state") == "latched"]
    if not latch_events:
        raise RuntimeError("explicit downstream stop latch was not observed")
    latch_ns = min(int(x["monotonic_ns"]) for x in latch_events)
    over_limit = [x for x in age_rows if float(x["command_age_ms"]) > 300.0]
    pre_latch_over_limit = [x for x in over_limit if int(x["monotonic_ns"]) < latch_ns
                            or x.get("state") == "active"]
    if expired or max_active_age > 300.0 or pre_latch_over_limit:
        raise RuntimeError("watchdog expired or command age exceeded 300 ms while active")
    max_all_age = max((float(x["command_age_ms"]) for x in age_rows), default=-1.0)
    max_post_latch_age = max((float(x["command_age_ms"]) for x in over_limit
                              if int(x["monotonic_ns"]) >= latch_ns), default=-1.0)
    endpoints = json.loads((run / "gazebo_command_endpoints.json").read_text())
    topic_counts = {x["topic"]: (len(x["publishers"]), len(x["subscribers"]))
                    for x in endpoints["topics"]}
    if any(counts != (1, 1) for counts in topic_counts.values()):
        raise RuntimeError("Gazebo command topic ownership is not exclusive")
    goals = read_csv(run / "goal_samples.csv")
    if not goals or goals[0].get("frame_id") != "odom":
        raise RuntimeError("goal sample is not in the audited odometry frame")
    goal_x, goal_y = float(goals[0]["x"]), float(goals[0]["y"])
    first_odom, last_odom = odom_rows_raw[0], odom_rows_raw[-1]
    wrap = lambda a: (a + math.pi) % (2.0 * math.pi) - math.pi
    def goal_error(sample: dict[str, str]) -> tuple[float, float]:
        dx = goal_x - float(sample["x"])
        dy = goal_y - float(sample["y"])
        return math.hypot(dx, dy), wrap(math.atan2(dy, dx) - float(sample["yaw"]))
    initial_distance, initial_error = goal_error(first_odom)
    final_distance, final_error = goal_error(last_odom)
    audit_result = {
        "audit_result": "PASS",
        "run_result_original": result["result"],
        "algorithm": expected_algorithm,
        "boot_id": boot,
        "policy_checkpoint_sha256": result["policy"]["checkpoint_sha256"],
        "policy_candidates": result["candidate_count"],
        "nonzero_final_commands_before_stop": result["nonzero_final_command_count"],
        "nonzero_final_commands_after_terminal": len(nonzero_after),
        "unique_supervisor_final_owner": True,
        "candidate_worker_gid_matched": True,
        "arm_supervisor_and_gazebo": True,
        "independent_abort_success": True,
        "gazebo_command_topic_pub_sub_counts": topic_counts,
        "watchdog_expiration_events": len(expired),
        "watchdog_limit_ms": 300,
        "max_active_command_age_ms": max_active_age,
        "max_all_event_command_age_ms": max_all_age,
        "max_post_latch_command_age_ms": max_post_latch_age,
        "post_latch_over_300ms_record_count": len(over_limit) - len(pre_latch_over_limit),
        "gazebo_zero_latch_wall_s_after_trigger": latch_wall - trigger,
        "target_reactivation_count": 0,
        "stop_acceptance_limits": {
            "wall_s": STOP_TIME, "dwell_sim_s": DWELL,
            "linear_speed_mps": STOP_SPEED, "angular_speed_radps": ANGULAR_STOP_SPEED,
            "distance_m": STOP_DISTANCE, "rotation_rad": ANGULAR_STOP_ROTATION,
        },
        "independent_stop_verifier": stop,
        "goal_frame_id": "odom",
        "goal_distance_initial_odom_m": initial_distance,
        "goal_distance_final_odom_m": final_distance,
        "goal_distance_change_odom_m": final_distance - initial_distance,
        "initial_abs_heading_error_rad": abs(initial_error),
        "final_abs_heading_error_rad": abs(final_error),
        "heading_error_reduction_rad": abs(initial_error) - abs(final_error),
        "goal_reached": bool(result.get("goal_reached", False)),
        "scope_note": "Bounded B1b policy motion only; no navigation episode, training, or benchmark.",
    }
    out = run / "post_run_independent_audit_v2.json"
    if out.exists():
        raise FileExistsError(out)
    out.write_text(json.dumps(audit_result, indent=2) + "\n", encoding="utf-8")
    return audit_result

if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("usage: audit_bounded_policy_run_v2.py RUN_DIR PPO|SAC")
    print(json.dumps(audit(Path(sys.argv[1]), sys.argv[2].upper()), indent=2))
