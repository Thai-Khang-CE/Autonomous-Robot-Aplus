#!/usr/bin/env python3
"""Generate a bounded Stage C Nav2 config from the installed Jazzy defaults."""

from __future__ import annotations

import argparse
from pathlib import Path

import yaml


DEFAULTS = Path("/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml")
OUTPUT = Path("ai/configs/navigation_benchmark/nav2_params.yaml")


def _params(config: dict, node: str) -> dict:
    return config[node]["ros__parameters"]


def _nested_params(config: dict, node: str, child: str) -> dict:
    return config[node][child]["ros__parameters"]


def generate(defaults_path: Path = DEFAULTS, output_path: Path = OUTPUT) -> Path:
    config = yaml.safe_load(defaults_path.read_text(encoding="utf-8"))

    controller = _params(config, "controller_server")
    controller["enable_stamped_cmd_vel"] = True
    controller["general_goal_checker"]["xy_goal_tolerance"] = 0.25
    controller["general_goal_checker"]["yaw_goal_tolerance"] = 3.14159
    controller["progress_checker"]["required_movement_radius"] = 0.10
    controller["progress_checker"]["movement_time_allowance"] = 20.0
    follow_path = controller["FollowPath"]
    follow_path["vx_max"] = 0.05
    follow_path["vx_min"] = 0.0
    follow_path["wz_max"] = 0.1
    follow_path["ax_max"] = 0.12
    follow_path["ax_min"] = -0.12
    follow_path["az_max"] = 0.6
    follow_path["vx_std"] = 0.02
    follow_path["wz_std"] = 0.04
    follow_path["batch_size"] = 512
    follow_path["visualize"] = False

    behavior = _params(config, "behavior_server")
    behavior["enable_stamped_cmd_vel"] = True

    smoother = _params(config, "velocity_smoother")
    smoother["enable_stamped_cmd_vel"] = True
    smoother["max_velocity"] = [0.05, 0.0, 0.1]
    smoother["min_velocity"] = [0.0, 0.0, -0.1]
    smoother["max_accel"] = [0.12, 0.0, 0.6]
    smoother["max_decel"] = [-0.12, 0.0, -0.6]
    smoother["velocity_timeout"] = 0.3

    collision = _params(config, "collision_monitor")
    collision["enable_stamped_cmd_vel"] = True
    collision["cmd_vel_in_topic"] = "cmd_vel_smoothed"
    collision["cmd_vel_out_topic"] = "/cmd_vel_nav_candidate"

    for node in ("local_costmap", "global_costmap"):
        costmap = _nested_params(config, node, node)
        costmap["robot_radius"] = 0.208
        costmap.pop("footprint", None)
        costmap.pop("footprint_padding", None)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(
        yaml.safe_dump(config, sort_keys=False, allow_unicode=True), encoding="utf-8"
    )
    return output_path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--defaults", type=Path, default=DEFAULTS)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    print(generate(args.defaults, args.output))


if __name__ == "__main__":
    main()
