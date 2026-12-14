"""Compare Stage A nearest-ray observations with 2D rays and sector minima offline."""

import argparse
import json
import math
from hashlib import sha256
from pathlib import Path

import numpy as np
import yaml

from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.scan_observation import LaserScan, PlanarGoal, PlanarPose, ScanPreprocessor
from robot_aplus_rl.sensors import cast_rays, ray_angles


def compare(scan, pose, processor, config, reference=None):
    targets = ray_angles(config.num_rays)
    angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
    errors = np.abs((angles - targets[:, None] + math.pi) % math.tau - math.pi)
    goal = PlanarGoal(pose.frame_id, pose.x + 2.0, pose.y)
    observed = processor.build(scan, pose, goal).observation[:8].astype(float) * config.max_range
    sectors = np.where(errors <= math.pi / 8, scan.ranges, np.inf).min(axis=1)
    sectors = np.minimum(sectors, config.max_range)

    def diff(left, right):
        delta = np.abs(left - right)
        return {"mae_m": round(float(delta.mean()), 6), "max_m": round(float(delta.max()), 6)}

    report = {
        "nearest_vs_sector": diff(observed, sectors),
        "nearest_m": observed.round(6).tolist(),
        "sector_m": sectors.round(6).tolist(),
        "max_angular_error_deg": round(float(np.degrees(errors.min(axis=1).max())), 6),
    }
    if reference is not None:
        report["nearest_vs_2d"] = diff(observed, reference)
        report["sector_vs_2d"] = diff(sectors, reference)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan", type=Path, required=True)
    args = parser.parse_args()
    config = load_env_config()
    processor = ScanPreprocessor(config)
    headings = ray_angles(config.num_rays)
    angles = np.linspace(-math.pi, math.pi, 360)
    reports = {}
    for name, pose_tuple, obstacles, omitted_from_elevated_scan, dx in (
        ("empty_center", (3.0, 3.0, 0.0), [], False, 0.0),
        ("rotated_near_wall", (0.8, 1.2, 0.37), [], False, 0.0),
        ("obstacle_between_rays", (2.0, 2.0, 0.0), [(3.2, 2.26, 0.09)], False, 0.0),
        ("low_obstacle_below_scan", (2.0, 2.0, 0.0), [(3.0, 2.0, 0.20)], True, 0.0),
        ("translated_origin_counterexample", (0.8, 1.2, 0.0), [], False, 0.15),
    ):
        x, y, yaw = pose_tuple
        pose = PlanarPose("odom", x, y, yaw)
        obstacle_array = np.asarray(obstacles).reshape(-1, 3)
        visible = np.empty((0, 3)) if omitted_from_elevated_scan else obstacle_array
        reference = cast_rays(x, y, yaw, headings, obstacle_array, config.world_size, config.max_range)
        ranges = cast_rays(x + dx, y, yaw, angles, visible, config.world_size, 10.0)
        scan = LaserScan("lidar_link", ranges, -math.pi, math.tau / 359, 0.08, 10, math.pi)
        reports[name] = compare(scan, pose, processor, config, reference)
        if dx:
            reports[name]["notes"] = "Counterfactual false zero-offset assumption; production rejects translated mounts."

    raw = args.scan.read_bytes()
    message = next(yaml.safe_load_all(raw))
    scan = LaserScan(
        message["header"]["frame_id"], message["ranges"], message["angle_min"],
        message["angle_increment"], message["range_min"], message["range_max"], message["angle_max"],
    )
    report = compare(scan, PlanarPose("odom", 0.0, 0.0, 0.0), processor, config)
    report["sha256"] = sha256(raw).hexdigest()
    report["notes"] = "No synchronized matched 2D scene; compare methods on the same recorded scan."
    reports["recorded_gazebo_indoor"] = report
    print(json.dumps(reports, indent=2))


if __name__ == "__main__":
    main()
