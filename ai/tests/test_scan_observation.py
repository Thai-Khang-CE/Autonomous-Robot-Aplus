from dataclasses import replace
import math

import numpy as np
import pytest

from robot_aplus_rl.scan_observation import (
    LaserScan,
    PlanarGoal,
    PlanarPose,
    ScanMount,
    ScanPreprocessor,
)
from robot_aplus_rl.scenarios import custom_scenario
from robot_aplus_rl.sensors import cast_rays, ray_angles


def test_full_observation_matches_numerical_environment(cfg, env):
    pose = PlanarPose("odom", 2.0, 3.0, math.pi / 5)
    goal = PlanarGoal("odom", 5.0, 4.0)
    obstacles = [(3.0, 3.7, 0.3)]
    scenario = custom_scenario((pose.x, pose.y, pose.yaw), (goal.x, goal.y), obstacles)
    expected, _ = env.reset(options={"scenario": scenario})
    ranges = cast_rays(
        pose.x, pose.y, pose.yaw, ray_angles(360), scenario.obstacles, cfg.world_size, 10.0
    )
    scan = LaserScan("lidar_link", ranges, 0.0, math.tau / 360, 0.08, 10.0)
    result = ScanPreprocessor(cfg).build(scan, pose, goal)
    np.testing.assert_allclose(result.observation, expected, atol=1e-7, rtol=0)
    assert result.observation.dtype == np.float32


def test_reverse_scan_and_rotated_mount_keep_front_first(cfg):
    processor = ScanPreprocessor(cfg, ScanMount(yaw=math.pi / 2))
    pose = PlanarPose("odom", 0.0, 0.0, math.pi / 2)
    goal = PlanarGoal("odom", 10.0, 0.0)
    ranges = (2.0, 2.25, 2.5, 2.75, 3.0, 3.25, 1.5, 1.75)
    forward = LaserScan("lidar_link", ranges, 0.0, math.pi / 4, 0.08, 10.0)
    backward = replace(
        forward, ranges=ranges[::-1], angle_min=7 * math.pi / 4, angle_increment=-math.pi / 4
    )
    first = processor.build(forward, pose, goal).observation
    second = processor.build(backward, pose, goal).observation
    np.testing.assert_array_equal(first, second)
    np.testing.assert_allclose(first[:8], [v / cfg.max_range for v in ranges[-2:] + ranges[:-2]])
    np.testing.assert_allclose(first[8:], [1.0, -1.0, 0.0], atol=1e-7)


def test_duplicate_seam_and_no_return_convention(cfg):
    ranges = [float("inf")] * 9
    ranges[0], ranges[-1] = 1.5, 1.0
    scan = LaserScan("lidar_link", ranges, -math.pi, math.pi / 4, 0.08, 10.0)
    pose, goal = PlanarPose("odom", 0.0, 0.0, 0.0), PlanarGoal("odom", 2.0, 0.0)
    with pytest.raises(ValueError, match="invalid return"):
        ScanPreprocessor(cfg).build(scan, pose, goal)

    processor = ScanPreprocessor(cfg, ScanMount(is_positive_infinity_no_return=True))
    result = processor.build(scan, pose, goal)
    assert result.observation[4] == pytest.approx(1.0 / cfg.max_range)
    assert result.observation[0] == 1.0
    assert result.minimum_range == 1.0


@pytest.mark.parametrize(
    "changes",
    [
        {"ranges": ()},
        {"ranges": (2.0,) * 7},
        {"ranges": (2.0,) * 10},
        {"ranges": ([2.0],) * 8},
        {"ranges": (float("nan"),) + (2.0,) * 7},
        {"ranges": (float("-inf"),) + (2.0,) * 7},
        {"ranges": (0.05,) + (2.0,) * 7},
        {"ranges": (10.1,) + (2.0,) * 7},
        {"ranges": (1j,) + (2.0,) * 7},
        {"angle_increment": 0.0},
        {"angle_max": math.pi},
        {"angle_max": float("inf")},
        {"angle_min": float("nan")},
        {"range_max": 3.0},
        {"frame_id": "unexpected"},
    ],
)
def test_unsupported_scan_is_rejected(cfg, changes):
    scan = LaserScan("lidar_link", (2.0,) * 8, 0.0, math.pi / 4, 0.08, 10.0)
    with pytest.raises(ValueError):
        ScanPreprocessor(cfg).build(
            replace(scan, **changes), PlanarPose("odom", 0.0, 0.0, 0.0), PlanarGoal("odom", 2.0, 0.0)
        )


def test_unresolved_transforms_are_rejected(cfg):
    scan = LaserScan("lidar_link", (2.0,) * 8, 0.0, math.pi / 4, 0.08, 10.0)
    with pytest.raises(ValueError, match="share a frame"):
        ScanPreprocessor(cfg).build(scan, PlanarPose("odom", 0.0, 0.0, 0.0), PlanarGoal("map", 2.0, 0.0))
    with pytest.raises(ValueError, match="translated lidar"):
        ScanMount(x=0.01)
