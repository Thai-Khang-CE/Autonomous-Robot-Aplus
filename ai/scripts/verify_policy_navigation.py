"""Short, bounded PPO/SAC simulation probes; no benchmark or training."""

import argparse
from bisect import bisect_left
from contextlib import ExitStack
from concurrent.futures import ThreadPoolExecutor
import csv
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re
import signal
import sys
from time import monotonic

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from gz.msgs10.boolean_pb2 import Boolean as GazeboBoolean
from gz.msgs10.stringmsg_pb2 import StringMsg as GazeboString
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.scan_observation import (
    LaserScan as OfflineScan, PlanarGoal, PlanarPose, ScanPreprocessor,
)
from qualify_gazebo_stop import (
    ANGULAR_STOP_ROTATION, ANGULAR_STOP_SPEED, ARM, DWELL, ODOM,
    STOP_DISTANCE, STOP_SPEED, STOP_TIME, ground_truth, pose_sample, save_rows,
)
from verify_gazebo_command_path import ESTOP, GUARDED, STATUS, TOPIC, command, process, service

GOAL_X = 0.8
LINEAR_CAP = 0.02
ANGULAR_CAP = 0.04
STOP_EVENT = "/model/robot_aplus/command_watchdog/stop_event"
PHASES = ("preflight", "policy_readiness", "timeout", "sensor_loss", "emergency_stop", "bounded_navigation")


def dispatch_immediate_stop(requests, gazebo, publisher, event_id):
    """Send one correlated stop through independent Gazebo and ROS paths."""
    request = requests.submit(
        gazebo.request, STOP_EVENT, GazeboString(data=event_id),
        GazeboString, GazeboString, 1500,
    )
    publisher.publish(String(data=event_id))
    return request


def fixture_fingerprint():
    share = Path(get_package_share_directory("robot_aplus_simulation"))
    paths = (
        share.parents[1] / "lib/libcommand_watchdog.so",
        share / "worlds/motion_safety_fixture.sdf",
        share / "urdf/simulation.urdf.xacro",
        share / "config/bridge.yaml",
        share / "config/bridge_policy_isolated.yaml",
        Path(__file__).resolve().parents[1] / "src/robot_aplus_rl/ros_policy_worker.py",
    )
    return {path.name: sha256(path.read_bytes()).hexdigest() for path in paths}


def verify_stopping(truth, odometry, fault):
    before = [row for row in odometry if fault - 0.15 <= row[1] <= fault]
    assert any(row[4] >= 0.005 or abs(row[6]) >= 0.015 for row in before), (
        "no odometry motion before fault"
    )
    before_truth = [(a, b) for a, b in zip(truth, truth[1:])
                    if b[0] > a[0] and fault - 0.15 <= b[1] <= fault]
    assert any(math.dist(a[2:4], b[2:4]) >= 0.00001
               or abs(b[6] - a[6]) >= 0.00001 for a, b in before_truth), (
        "no Gazebo pose motion before fault"
    )
    base = max((row for row in truth if row[1] <= fault), key=lambda row: row[1])
    after = [row for row in truth if row[1] >= fault]
    stop_truth = next((
        row for index, row in enumerate(after)
        if (window := [v for v in after[index:]
                       if row[0] <= v[0] <= row[0] + DWELL + 0.05])
        and len(window) >= 4 and window[-1][0] - row[0] + 1e-9 >= DWELL
        and all(v[5] and math.dist(row[2:4], v[2:4]) <= STOP_SPEED * DWELL
                and abs(v[6] - row[6]) <= ANGULAR_STOP_SPEED * DWELL
                for v in window)
    ), None)
    stop_odom = next((
        row for index, row in enumerate(odometry)
        if row[1] >= fault and abs(row[4]) <= STOP_SPEED
        and abs(row[6]) <= ANGULAR_STOP_SPEED
        and (window := [v for v in odometry[index:]
                       if row[0] <= v[0] <= row[0] + DWELL + 0.05])
        and len(window) >= 4 and window[-1][0] - row[0] + 1e-9 >= DWELL
        and all(abs(v[4]) <= STOP_SPEED and abs(v[6]) <= ANGULAR_STOP_SPEED
                for v in window)
    ), None)
    assert stop_truth is not None and stop_odom is not None, (
        "odometry and Gazebo must settle after fault"
    )
    travel = max(math.dist(base[2:4], row[2:4]) for row in after)
    yaw = max(abs(row[6] - base[6]) for row in after)
    odom_before = max(before, key=lambda row: row[1])
    odom_travel = max(math.dist(odom_before[2:4], row[2:4])
                      for row in odometry if row[1] >= fault)
    odom_yaw = max(abs(row[5] - odom_before[5])
                   for row in odometry if row[1] >= fault)
    assert max(travel, odom_travel) <= STOP_DISTANCE
    assert max(yaw, odom_yaw) <= ANGULAR_STOP_ROTATION
    wall_truth = stop_truth[1] - fault
    wall_odom = stop_odom[1] - fault
    assert max(wall_truth, wall_odom) <= STOP_TIME
    return {
        "stop_gazebo_wall_s": wall_truth, "stop_odom_wall_s": wall_odom,
        "confirmed_stopped_ground_sim": stop_truth[0],
        "confirmed_stopped_odom_sim": stop_odom[0],
        "post_fault_ground_travel_m": travel, "post_fault_odom_travel_m": odom_travel,
        "post_fault_ground_rotation_rad": yaw, "post_fault_odom_rotation_rad": odom_yaw,
        "final_odom_mps": odometry[-1][4], "final_odom_radps": odometry[-1][6],
    }


def record_observations(path, scans, odometry):
    processor = ScanPreprocessor(load_env_config())
    rows = []
    scan_times = [stamp for stamp, _ in scans]
    for sample in odometry:
        i = bisect_left(scan_times, sample[0])
        candidates = [j for j in (i - 1, i) if 0 <= j < len(scans)]
        if not candidates:
            continue
        j = min(candidates, key=lambda index: abs(scans[index][0] - sample[0]))
        scan_time, scan = scans[j]
        if abs(scan_time - sample[0]) > 0.15:
            continue
        reading = OfflineScan(scan.header.frame_id, scan.ranges, scan.angle_min,
                              scan.angle_increment, scan.range_min, scan.range_max,
                              scan.angle_max)
        try:
            obs = processor.build(
                reading, PlanarPose("odom", sample[2], sample[3], sample[5]),
                PlanarGoal("odom", GOAL_X, 0.0),
            )
        except (ValueError, TypeError):
            continue
        rows.append((sample[0], scan_time, sample[1], *map(float, obs.observation),
                     obs.minimum_range))
    save_rows(path, ("odom_sim", "scan_sim", "receipt_wall",
                     *(f"observation_{i}" for i in range(11)), "minimum_range_m"), rows)
    return len(rows)


def probe(args):
    directory = args.output
    directory.mkdir(parents=True, exist_ok=True)
    if args.phase != "preflight":
        if args.preflight is None or json.loads(args.preflight.read_text()) != fixture_fingerprint():
            raise RuntimeError("matching no-motion preflight is required")
        if not args.checkpoint or not args.expected_sha256 or not args.algorithm:
            raise ValueError("policy identity is required")
        actual_hash = sha256(args.checkpoint.read_bytes()).hexdigest()
        assert actual_hash == args.expected_sha256, "checkpoint changed"
        (directory / "run_config.json").write_text(json.dumps({
            "algorithm": args.algorithm, "checkpoint": str(args.checkpoint),
            "checkpoint_sha256": actual_hash, "world": "motion_safety_fixture",
            "start_xy_yaw": [0.0, 0.0, 0.0], "goal_xy": [GOAL_X, 0.0],
            "worker_linear_cap_mps": LINEAR_CAP,
            "worker_angular_cap_radps": ANGULAR_CAP,
            "stop_time_wall_s": STOP_TIME, "stop_distance_m": STOP_DISTANCE,
            "stop_rotation_rad": ANGULAR_STOP_ROTATION,
            "fixture_fingerprint": fixture_fingerprint(),
        }, indent=2))
    status_log = directory / "watchdog.log"
    launch_log = directory / "launch.log"
    odometry, scans, candidates, accepted = [], [], [], []
    with ExitStack() as stack:
        worker = None
        gazebo = GazeboNode()
        assert len(gazebo.topic_info("/world/aplus/clock")[0]) == 0, (
            "stale Gazebo world clock publisher before launch"
        )
        assert len(gazebo.topic_info("/clock")[0]) == 0, (
            "stale Gazebo root clock publisher before launch"
        )
        launch = process(stack, launch_log, "timeout", "-k", "6s", "-s", "INT", "90s",
                         "ros2", "launch", "robot_aplus_simulation", "simulation.launch.py",
                         "gui:=false", "world:=motion_safety_fixture",
                         "isolated_scan_bridge:=true")
        process(stack, status_log, "gz", "topic", "-e", "-t", STATUS)
        process(stack, directory / "odometry_bridge.log", "ros2", "run", "ros_gz_bridge",
                "parameter_bridge", f"{ODOM}@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                "--ros-args", "-r", f"{ODOM}:=/qualification/odometry")
        requests = stack.enter_context(ThreadPoolExecutor(max_workers=1))
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("policy_navigation_probe")
        stack.callback(node.destroy_node)
        node.create_subscription(LaserScan, "/scan",
                                 lambda m: scans.append((
                                     m.header.stamp.sec + m.header.stamp.nanosec / 1e9, m
                                 )), qos_profile_sensor_data)
        node.create_subscription(Odometry, "/qualification/odometry",
                                 lambda m: odometry.append(pose_sample(m)),
                                 qos_profile_sensor_data)
        node.create_subscription(TwistStamped, "/cmd_vel_policy",
                                 lambda m: candidates.append((
                                     monotonic(), m.header.stamp.sec +
                                     m.header.stamp.nanosec / 1e9,
                                     m.twist.linear.x, m.twist.angular.z,
                                 )), 30)
        node.create_subscription(Twist, "/cmd_vel",
                                 lambda m: accepted.append((
                                     monotonic(), m.linear.x, m.angular.z
                                 )), 30)
        goals = node.create_publisher(PoseStamped, "/goal_pose", 1)
        stop_requests = node.create_publisher(String, "/policy_safety/stop_request", 10)
        goal = PoseStamped()
        goal.header.frame_id = "odom"
        goal.pose.position.x = GOAL_X
        goal.pose.orientation.w = 1.0
        next_goal = 0.0

        def wait(predicate, seconds):
            nonlocal next_goal
            deadline = monotonic() + seconds
            while monotonic() < deadline:
                if launch.poll() is not None:
                    raise RuntimeError("Gazebo launch exited")
                now = monotonic()
                if now >= next_goal:
                    goals.publish(goal)
                    next_goal = now + 0.1
                rclpy.spin_once(node, timeout_sec=0.01)
                if predicate():
                    return
            raise TimeoutError(f"{args.phase} condition not reached")

        wait(lambda: len(scans) >= 3 and len(odometry) >= 3
             and len(node.get_publishers_info_by_topic("/clock")) == 1
             and len(gazebo.topic_info("/world/aplus/clock")[0]) == 1, 30)
        assert len(node.get_publishers_info_by_topic("/clock")) == 1, (
            "ROS clock must have exactly one publisher"
        )
        assert len(gazebo.topic_info("/world/aplus/clock")[0]) == 1, (
            "Gazebo world clock must have exactly one publisher"
        )
        assert len(gazebo.topic_info("/clock")[0]) == 1, (
            "Gazebo root clock must have exactly one publisher"
        )
        assert all(len(scan.ranges) == 360 and all(math.isfinite(x) for x in scan.ranges)
                   for _, scan in scans[-3:]), "fixture LaserScan is not healthy"
        assert abs(odometry[-1][2]) < 0.005 and abs(odometry[-1][3]) < 0.005
        assert abs(odometry[-1][5]) < 0.005
        assert not node.get_publishers_info_by_topic("/cmd_vel")
        supervisor = process(stack, directory / "supervisor.log", sys.executable,
                             "-m", "robot_aplus_rl.ros_command_supervisor")
        wait(lambda: bool(accepted) and any(
            row[4] == "zero_only" for row in ground_truth(status_log)
        ), 12)
        assert [x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel")] == [
            "command_safety_supervisor"
        ]
        assert len(node.get_publishers_info_by_topic("/scan")) == 1
        for topic in (TOPIC, GUARDED):
            listing = command("gz", "topic", "-i", "-t", topic)
            assert len(re.findall(r"tcp://", listing.split("Subscribers", 1)[0])) == 1
        ok, response = gazebo.request(
            ESTOP, GazeboBoolean(data=False), GazeboBoolean, GazeboBoolean, 1500
        )
        assert ok and not response.data
        if args.phase == "preflight":
            event_id = f"preflight-{os.getpid()}"
            trigger = monotonic()
            ok, response = gazebo.request(
                STOP_EVENT, GazeboString(data=event_id), GazeboString, GazeboString, 1500
            )
            acknowledged = monotonic()
            assert ok and response.data == event_id
            wait(lambda: f"stop_event={event_id}" in status_log.read_text()
                 and any(row[4] == "emergency_stop" and row[5]
                         for row in ground_truth(status_log)), 2)
            received = re.search(
                rf"stop_event={event_id} stop_received_wall=([0-9.]+)",
                status_log.read_text()
            )
            assert received is not None
            assert trigger <= float(received.group(1)) <= acknowledged
            assert all(v == 0 and w == 0 for _, v, w in accepted)
            (directory / "preflight_stop_event.json").write_text(json.dumps({
                "event_id": event_id, "trigger_monotonic_wall": trigger,
                "downstream_received_wall": float(received.group(1)),
                "acknowledged_monotonic_wall": acknowledged,
            }, indent=2))
            (directory / "approved_policy_fixture.json").write_text(
                json.dumps(fixture_fingerprint(), indent=2)
            )
            print(json.dumps({"phase": "preflight", "pass": True,
                              "scan_count": len(scans[-1][1].ranges)}), flush=True)
            return

        # Start inference only after a single advancing simulator clock and
        # fresh fixture data exist; a stale simulator is rejected before launch.
        worker = process(
            stack, directory / "worker.log", sys.executable, "-m",
            "robot_aplus_rl.ros_policy_worker", "--algorithm", args.algorithm,
            "--checkpoint", str(args.checkpoint), "--expected-sha256",
            args.expected_sha256, "--ros-args", "-p",
            "qualification_max_linear_mps:=0.02", "-p",
            "qualification_max_angular_radps:=0.04",
        )
        # Cleanup releases a paused worker only after the downstream e-stop callback.
        stack.callback(lambda: os.kill(worker.pid, signal.SIGCONT)
                       if worker.poll() is None else None)
        wait(lambda: len(candidates) >= 2 and len(
            node.get_publishers_info_by_topic("/cmd_vel_policy")) == 1, 40)
        if args.phase == "policy_readiness":
            wait(lambda: len(candidates) >= 8, 3)
            save_rows(directory / "candidates.csv",
                      ("receipt_wall", "created_wall", "vx", "yaw_rate"), candidates)
            print(json.dumps({"phase": args.phase, "algorithm": args.algorithm,
                              "candidate_count": len(candidates),
                              "nonzero_candidates": sum(v > 0 or w != 0
                                                        for _, _, v, w in candidates),
                              "worker_log": str(directory / "worker.log")}), flush=True)
            return
        assert [x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel_policy")] == [
            "policy_worker"
        ]
        # A loaded worker can publish a few initial zeros while ROS time and inputs settle.
        # Require a recent usable policy output before starting the short arm lease.
        wait(lambda: any(v > 0 or abs(w) > 0 for _, _, v, w in candidates[-3:])
             and len(scans) >= 3 and abs(scans[-1][0] - odometry[-1][0]) < 0.25, 8)
        arm = node.create_client(Trigger, "/policy_safety/arm")
        assert arm.wait_for_service(timeout_sec=2)
        for _ in range(5):
            result = arm.call_async(Trigger.Request())
            wait(result.done, 2)
            if result.result().success:
                break
        else:
            raise AssertionError("supervisor arm refused despite fresh inputs")
        # Timer process is independent of policy inference, bridge and supervisor.
        process(stack, directory / "external_abort.log", "bash", "-c",
                'sleep 4; exec gz service -s "$1" --reqtype gz.msgs.Boolean '
                '--reptype gz.msgs.Boolean --timeout 1500 --req "data: true"',
                "abort", ESTOP)
        stack.callback(lambda: service(
            ESTOP, "gz.msgs.Boolean", "gz.msgs.Boolean", "data: true", "data: true"
        ))
        armed_at = monotonic()
        ok, response = gazebo.request(
            ARM, GazeboBoolean(data=True), GazeboBoolean, GazeboBoolean, 1500
        )
        assert ok and response.data, "Gazebo qualification arm refused"
        (directory / "arm.json").write_text(json.dumps({"wall": armed_at, "success": True}))
        try:
            wait(lambda: bool(odometry) and bool(accepted) and (
                odometry[-1][4] >= 0.006 or abs(odometry[-1][6]) >= 0.015
            ) and any(v > 0 or abs(w) > 0 for _, v, w in accepted[-8:]), 1.2)
            first_motion = monotonic()
            motion_window = 0.8 if args.phase == "bounded_navigation" else 0.16
            wait(lambda: monotonic() - first_motion >= motion_window,
                 motion_window + 0.2)
            truth_before = ground_truth(status_log)
            assert math.dist(truth_before[0][2:4], truth_before[-1][2:4]) >= 0.0001 or (
                abs(truth_before[-1][6] - truth_before[0][6]) >= 0.0001
            ), "Gazebo pose did not move"
            fault = monotonic()
            event_id = f"{args.algorithm}-{args.phase}-{os.getpid()}"
            (directory / "stop_trigger.json").write_text(json.dumps({
                "event_id": event_id, "monotonic_wall": fault,
                "sim_time_latest_odom": odometry[-1][0],
                "phase": args.phase,
            }, indent=2))
            reason_offset = (directory / "supervisor.log").stat().st_size
            if args.phase == "timeout":
                os.kill(worker.pid, signal.SIGSTOP)
            elif args.phase == "sensor_loss":
                matches = re.findall(
                    r"\[parameter_bridge-\d+\]: process started with pid \[(\d+)\]",
                    launch_log.read_text()
                )
                assert len(matches) == 2, matches
                os.kill(int(matches[-1]), signal.SIGKILL)
                (directory / "fault.json").write_text(json.dumps({
                    "wall": fault, "scan_bridge_pid": int(matches[-1]),
                    "main_bridge_pid": int(matches[0]),
                }))
            elif args.phase in ("emergency_stop", "bounded_navigation"):
                # The downstream event service is independent of ROS, policy and bridge.
                # ROS receives the same ID to trace supervisor detection/zero publication.
                request = dispatch_immediate_stop(
                    requests, gazebo, stop_requests, event_id
                )
                wait(lambda: f"stop_event={event_id}" in status_log.read_text()
                     and any(row[4] == "emergency_stop" for row in ground_truth(status_log)),
                     0.70)
                ok, response = request.result(timeout=1)
                assert ok and response.data == event_id
            wait_until = monotonic() + 1.30
            wait(lambda: monotonic() >= wait_until, 1.55)
            truth = ground_truth(status_log)
            metrics = verify_stopping(truth, odometry, fault)
            reasons = re.findall(
                r"command_safety_reason=(\w+)",
                (directory / "supervisor.log").read_text()[reason_offset:]
            )
            if args.phase == "timeout":
                assert "stale_command" in reasons, reasons
                assert any(row[4] == "leased" for row in truth if row[1] >= fault)
            elif args.phase == "sensor_loss":
                assert "stale_feedback" in reasons, reasons
                assert any(row[4] == "leased" for row in truth if row[1] >= fault)
            else:
                assert any(row[4] == "emergency_stop" for row in truth)
                event_lines = [line for line in status_log.read_text().splitlines()
                               if f"stop_event={event_id}" in line]
                assert event_lines, "no correlated downstream stop receipt"
                event_match = re.search(r"stop_received_wall=([0-9.]+)", event_lines[0])
                assert event_match is not None
                downstream_receipt = float(event_match.group(1))
                status_sim_match = re.search(r"sim=([0-9.]+)", event_lines[0])
                assert status_sim_match is not None
                # Python monotonic() and C++ steady_clock on this Linux host both use
                # CLOCK_MONOTONIC; a source receipt must bracket the local request.
                assert fault <= downstream_receipt <= monotonic()
                assert not any(row[4] == "qualification_boundary" and row[1] < downstream_receipt
                               for row in truth), "lease expired before emergency stop"
                supervisor_events = re.findall(
                    rf"stop_event={re.escape(event_id)} stage=(\w+) wall=([0-9.]+)",
                    (directory / "supervisor.log").read_text()
                )
                assert {stage for stage, _ in supervisor_events} >= {
                    "supervisor_detected", "zero_published"
                }, supervisor_events
                stages = {stage: float(wall) for stage, wall in supervisor_events}
                assert fault <= stages["supervisor_detected"] <= stages["zero_published"]
                zero_received = next((wall for wall, v, w in accepted
                                      if wall >= fault and v == 0 and w == 0), None)
                assert zero_received is not None
                before_odom = max((row for row in odometry if row[1] <= fault),
                                  key=lambda row: row[1])
                before_speed = max(abs(before_odom[4]), abs(before_odom[6]))
                deceleration = next((row for row in odometry if row[1] >= fault
                                     and max(abs(row[4]), abs(row[6])) <
                                     before_speed - 0.001), None)
                assert deceleration is not None, "no measured odometry deceleration"
                event_summary = {
                    "event_id": event_id, "trigger_monotonic_wall": fault,
                    "trigger_sim_latest_odom": before_odom[0],
                    "supervisor_detected_wall": stages["supervisor_detected"],
                    "zero_published_wall": stages["zero_published"],
                    "zero_observed_ros_wall": zero_received,
                    "downstream_received_wall": downstream_receipt,
                    "downstream_first_status_sim": float(status_sim_match.group(1)),
                    "first_deceleration_odom_wall": deceleration[1],
                    "first_deceleration_odom_sim": deceleration[0],
                    "confirmed_stopped_odom_wall": fault + metrics["stop_odom_wall_s"],
                    "confirmed_stopped_ground_wall": fault + metrics["stop_gazebo_wall_s"],
                    "confirmed_stopped_odom_sim": metrics["confirmed_stopped_odom_sim"],
                    "confirmed_stopped_ground_sim": metrics["confirmed_stopped_ground_sim"],
                    "stop_wall_limit_s": STOP_TIME,
                }
                (directory / "event_timeline.json").write_text(
                    json.dumps(event_summary, indent=2)
                )
            assert all(0 <= v <= LINEAR_CAP + 1e-9 and
                       abs(w) <= ANGULAR_CAP + 1e-9 for _, _, v, w in candidates)
            assert all(0 <= v <= LINEAR_CAP + 1e-9 and
                       abs(w) <= ANGULAR_CAP + 1e-9 for _, v, w in accepted)
            initial_distance = math.hypot(GOAL_X - odometry[0][2], odometry[0][3])
            final_distance = math.hypot(GOAL_X - odometry[-1][2], odometry[-1][3])
            nearest_wall_clearance = min(
                1.1 - max(abs(row[2]), abs(row[3])) - 0.18 for row in truth
            )
            assert nearest_wall_clearance > 0.70
            summary = {
                "phase": args.phase, "algorithm": args.algorithm, "pass": True,
                "checkpoint_sha256": args.expected_sha256, "fault_wall": fault,
                "first_motion_wall": first_motion,
                "initial_goal_distance_m": initial_distance,
                "final_goal_distance_m": final_distance,
                "goal_reached": final_distance <= load_env_config().goal_tolerance,
                "candidate_nonzero_count": sum(v > 0 or w != 0 for _, _, v, w in candidates),
                "accepted_nonzero_count": sum(v > 0 or w != 0 for _, v, w in accepted),
                "nearest_wall_clearance_m": nearest_wall_clearance,
                "contact_sensor": "NOT RUN",
                "stop_reasons": reasons,
                **metrics,
            }
            (directory / "result.json").write_text(json.dumps(summary, indent=2))
            print(json.dumps(summary), flush=True)
        finally:
            truth = ground_truth(status_log)
            save_rows(directory / "gazebo_pose.csv",
                      ("sim", "wall", "x", "y", "state", "wheel_targets_zero", "yaw"), truth)
            save_rows(directory / "odometry.csv",
                      ("sim", "wall", "x", "y", "vx", "yaw", "yaw_rate"), odometry)
            save_rows(directory / "candidates.csv",
                      ("receipt_wall", "created_wall", "vx", "yaw_rate"), candidates)
            save_rows(directory / "accepted_commands.csv",
                      ("receipt_wall", "vx", "yaw_rate"), accepted)
            save_rows(directory / "scan_health.csv",
                      ("sim", "count", "finite", "min_finite", "no_return"),
                      [(stamp, len(scan.ranges),
                        sum(math.isfinite(x) for x in scan.ranges),
                        min((x for x in scan.ranges if math.isfinite(x)), default=math.inf),
                        sum(x == math.inf for x in scan.ranges))
                       for stamp, scan in scans])
            count = record_observations(directory / "observations.csv", scans, odometry)
            print(json.dumps({"observation_rows": count}), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", required=True, choices=PHASES)
    parser.add_argument("--algorithm", choices=("ppo", "sac"))
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--expected-sha256")
    parser.add_argument("--preflight", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if (os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or not os.environ.get("ROS_DOMAIN_ID")
            or os.environ.get("ROS_STATIC_PEERS")
            or not os.environ.get("GZ_PARTITION", "").startswith(
                "robot_aplus_qualification_"
            )):
        raise SystemExit("requires isolated local ROS domain and Gazebo partition")
    probe(args)


if __name__ == "__main__":
    main()
