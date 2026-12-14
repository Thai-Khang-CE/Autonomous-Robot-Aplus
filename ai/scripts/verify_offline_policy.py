"""Replay a recorded LaserScan with synthetic pose, goal and clock; inference only."""

import argparse
import json
from dataclasses import asdict, replace
from hashlib import sha256
from pathlib import Path

import numpy as np
import yaml

from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.offline_control import (
    DecisionReason,
    OfflineInputs,
    OfflinePolicyAdapter,
    SensorStamp,
    Velocity,
)
from robot_aplus_rl.policy_runtime import PolicyRuntime, PolicyType
from robot_aplus_rl.scan_observation import LaserScan, PlanarGoal, PlanarPose, ScanPreprocessor


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--algorithm", type=PolicyType, choices=list(PolicyType), required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--expected-sha256", required=True, help="Digest from trusted evidence.")
    parser.add_argument("--scan", type=Path, required=True, help="One-message ROS LaserScan YAML.")
    args = parser.parse_args()

    raw_scan = args.scan.read_bytes()
    message = next(yaml.safe_load_all(raw_scan))
    scan = LaserScan(
        frame_id=message["header"]["frame_id"],
        ranges=message["ranges"],
        angle_min=message["angle_min"],
        angle_increment=message["angle_increment"],
        range_min=message["range_min"],
        range_max=message["range_max"],
        angle_max=message["angle_max"],
    )
    config = load_env_config()
    runtime = PolicyRuntime.load(
        args.checkpoint, args.algorithm, expected_sha256=args.expected_sha256
    )
    pose = PlanarPose("odom", 0.0, 0.0, 0.0)
    goal = PlanarGoal("odom", 2.0, 0.0)
    observation = ScanPreprocessor(config).build(scan, pose, goal)
    action = runtime.predict(observation.observation)
    np.testing.assert_array_equal(action, runtime.predict(observation.observation))

    adapter = OfflinePolicyAdapter(runtime, config)
    first = SensorStamp(1.0, 11.0)
    fresh = SensorStamp(1.2, 11.2)
    inputs = OfflineInputs(scan, first, pose, first, goal)
    arming = adapter.tick(inputs, sim_time=1.0, monotonic_time=11.0)
    decision = adapter.tick(
        replace(inputs, scan_stamp=fresh, pose_stamp=fresh), sim_time=1.2, monotonic_time=11.2
    )
    stale = adapter.tick(inputs, sim_time=1.4, monotonic_time=11.4)
    if (
        arming.reason != DecisionReason.ARMING
        or decision.reason != DecisionReason.APPLIED
        or stale.reason != DecisionReason.STALE_INPUT
        or stale.velocity != Velocity()
    ):
        raise RuntimeError(f"unexpected replay decisions: {arming}, {decision}, {stale}")

    print(json.dumps({
        "algorithm": args.algorithm,
        "checkpoint_sha256": args.expected_sha256.lower(),
        "scan_sha256": sha256(raw_scan).hexdigest(),
        "recorded_scan_stamp": message["header"]["stamp"],
        "pose_goal_and_timing": "synthetic; observation distances from the recorded scan",
        "scan_count": len(scan.ranges),
        "observation": observation.observation.tolist(),
        "action": action.tolist(),
        "arming": asdict(arming),
        "decision": asdict(decision),
        "stale": asdict(stale),
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
