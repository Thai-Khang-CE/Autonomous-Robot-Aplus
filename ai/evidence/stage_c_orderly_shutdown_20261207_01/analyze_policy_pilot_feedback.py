"""Replay recorded pilot scans with the two supported LaserScan interpretations."""
import csv
import json
import math
from pathlib import Path

from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.scan_observation import LaserScan, PlanarGoal, PlanarPose, ScanMount, ScanPreprocessor


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def analyze(path, reason):
    result = json.loads((path / "result.json").read_text())
    trace = [json.loads(line) for line in (path / "supervisor.jsonl").read_text().splitlines()]
    decisions = [row for row in trace if row["event"] == "supervisor_decision" and row["reason"] == reason]
    first = decisions[0]
    goal_row = read_csv(path / "goal_samples.csv")[0]
    goals = {tuple(float(row[key]) for key in ("x_odom", "y_odom")) for row in read_csv(path / "goal_samples.csv")}
    assert len(goals) == 1
    goal = PlanarGoal("odom", float(goal_row["x_odom"]), float(goal_row["y_odom"]))
    odom = {float(row["odometry_sim_time_s"]): row for row in read_csv(path / "odometry_samples.csv")}
    ground = read_csv(path / "episode_trajectory.csv")
    scan_rows = {
        float(row["scan_sim_time_s"]): row for row in read_csv(path / "laser_scan_samples.csv")
    }
    cfg = load_env_config()
    strict = ScanPreprocessor(cfg)
    gazebo = ScanPreprocessor(cfg, ScanMount(is_positive_infinity_no_return=True))
    captured = 0
    with_pos_inf = 0
    strict_rejects = 0
    gazebo_accepts = 0
    for decision in decisions:
        scan_row = scan_rows.get(decision["scan_sim_time"])
        odom_row = odom.get(decision["pose_sim_time"])
        if scan_row is None or odom_row is None:
            continue
        ranges = tuple(float(scan_row[f"range_{index:03d}"]) for index in range(360))
        scan = LaserScan(
            scan_row["frame_id"], ranges, float(scan_row["angle_min"]),
            float(scan_row["angle_increment"]), float(scan_row["range_min"]),
            float(scan_row["range_max"]),
        )
        pose = PlanarPose("odom", *(float(odom_row[key]) for key in ("x", "y", "yaw")))
        captured += 1
        with_pos_inf += math.inf in ranges
        try:
            strict.build(scan, pose, goal)
        except ValueError as exc:
            if str(exc) != "scan contains an invalid return":
                raise
            strict_rejects += 1
        try:
            gazebo.build(scan, pose, goal)
        except ValueError:
            pass
        else:
            gazebo_accepts += 1

    first_odom = odom[first["pose_sim_time"]]
    first_ground = min(ground, key=lambda row: abs(float(row["simulation_time_s"]) - first["sim_time"]))
    initial_ground = ground[0]
    yaw = float(initial_ground["gt_yaw_rad"])
    x, y = float(first_odom["x"]), float(first_odom["y"])
    predicted_x = float(initial_ground["gt_x_m"]) + math.cos(yaw) * x - math.sin(yaw) * y
    predicted_y = float(initial_ground["gt_y_m"]) + math.sin(yaw) * x + math.cos(yaw) * y
    return {
        "path": str(path), "algorithm": result["policy"]["algorithm"],
        "checkpoint_sha256": result["policy"]["checkpoint_sha256"],
        "reason": reason, "decisions": len(decisions), "with_scan_and_odom_by_sim_stamp": captured,
        "with_positive_infinity": with_pos_inf, "strict_rejects_invalid_return": strict_rejects,
        "gazebo_replay_accepts": gazebo_accepts, "first_decision_sim_time_s": first["sim_time"],
        "first_decision_odom_sim_time_s": first["pose_sim_time"],
        "closest_ground_truth_sim_time_s": float(first_ground["simulation_time_s"]),
        "first_decision_goal_distance_odom_m": math.dist((x, y), (goal.x, goal.y)),
        "first_decision_goal_distance_ground_truth_m": float(first_ground["goal_distance_m"]),
        "first_decision_pose_error_m": math.dist((predicted_x, predicted_y), (
            float(first_ground["gt_x_m"]), float(first_ground["gt_y_m"]),
        )),
        "closest_distance_ground_truth_m": min(float(row["goal_distance_m"]) for row in ground),
        "episode_outcome": result["episode"]["outcome"], "stop_metrics": result["stop_metrics"],
    }


base = Path("ai/evidence/stage_c_research_implementation01")
print(json.dumps({
    "scope": "offline replay; lookup by recorded simulation stamp, no cross-process message IDs",
    "scan_csv_limitation": "source angle_max was not exported",
    "pilots": [
        analyze(base / "open_validation_00_ppo_pilot_episode02", "goal_reached"),
        analyze(base / "open_validation_00_sac_pilot_episode01", "invalid_observation"),
    ],
}, indent=2))
