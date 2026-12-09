"""Bounded, supervised pulse tests for a simulation-only Gazebo fixture."""

import argparse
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
from time import monotonic, monotonic_ns

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from gz.msgs10.boolean_pb2 import Boolean as GazeboBoolean
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.scan_observation import (
    LaserScan as OfflineScan, PlanarGoal, PlanarPose, ScanMount, ScanPreprocessor,
)
from verify_gazebo_command_path import ESTOP, GUARDED, STATUS, TOPIC, command, process, service

PULSE = 0.025
ANGULAR_PULSE = 0.05
REVERSE_YAW_PULSE = -0.05
ARC_LINEAR_PULSE = 0.02
ARC_ANGULAR_PULSE = 0.04
ANGULAR_MOVING_SPEED = 0.02
ANGULAR_STOP_SPEED = 0.005
ANGULAR_STOP_ROTATION = 0.03
STOP_SPEED = 0.003
MOVING_SPEED = 0.008
STOP_TIME = 0.85
STOP_DISTANCE = 0.04
DWELL = 0.20
ARM = "/model/robot_aplus/command_watchdog/arm_qualification"
ODOM = "/model/robot_aplus/odometry"
PHASES = ("empty_scan", "preflight", "candidate_timeout", "supervisor_loss",
          "bridge_loss", "emergency_stop", "pause_resume",
          "angular_candidate_timeout", "angular_supervisor_loss",
          "angular_bridge_loss", "angular_emergency_stop",
          "reverse_yaw_candidate_timeout", "reverse_yaw_supervisor_loss",
          "reverse_yaw_bridge_loss", "reverse_yaw_emergency_stop",
          "arc_candidate_timeout", "arc_supervisor_loss",
          "arc_bridge_loss", "arc_emergency_stop")
PATTERN = re.compile(
    r'data: "(\S+) wheel_targets_zero=(\S+) sim=([\d.]+) wall=([\d.]+)'
    r'(?: boot=\S+ epoch=\d+ pid=\d+)? '
    r'x=([-\d.]+) y=([-\d.]+) yaw=([-\d.]+)'
    r'(?: stop_event=\S+ stop_received_wall=[\d.]+)?"'
)


def ground_truth(path):
    return [(float(sim), float(wall), float(x), float(y), state, zero == "true", float(yaw))
            for state, zero, sim, wall, x, y, yaw in PATTERN.findall(path.read_text(encoding="utf-8"))]


def simulator_fingerprint():
    share = Path(get_package_share_directory("robot_aplus_simulation"))
    paths = (share.parents[1] / "lib/libcommand_watchdog.so",
             share / "worlds/motion_safety_fixture.sdf", share / "urdf/simulation.urdf.xacro",
             share / "config/bridge.yaml")
    return {p.name: sha256(p.read_bytes()).hexdigest() for p in paths}


def latch_stop():
    service(ESTOP, "gz.msgs.Boolean", "gz.msgs.Boolean", "data: true", "data: true")


def candidate(publisher, speed, yaw_rate, stamp_ns):
    msg = TwistStamped()
    msg.header.frame_id = "base_link"
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 10**9)
    msg.twist.linear.x = speed
    msg.twist.angular.z = yaw_rate
    publisher.publish(msg)


def pose_sample(message):
    stamp = message.header.stamp
    point = message.pose.pose.position
    q = message.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                     1 - 2 * (q.y * q.y + q.z * q.z))
    return (stamp.sec + stamp.nanosec / 1e9, monotonic(), point.x, point.y,
            message.twist.twist.linear.x, yaw, message.twist.twist.angular.z)


def save_rows(path, columns, rows):
    with path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(columns)
        writer.writerows(rows)


def verify_pause_no_restart(truth, odometry, fault):
    paused = next(row for row in truth if row[4] == "paused")
    after_latch = [row for row in truth if row[1] >= paused[1]]
    resumed_index = next(i for i, row in enumerate(after_latch)
                         if row[0] > paused[0] + 0.001)
    resumed_truth = after_latch[resumed_index]
    last_paused_truth = after_latch[resumed_index - 1]
    pause_wall_min = last_paused_truth[1] - paused[1]
    pause_wall_max = resumed_truth[1] - paused[1]
    assert all(row[5] for row in after_latch), "latched pause allowed nonzero targets"
    # The first odometry interval may cross the pause boundary and retain pre-pause distance.
    resumed = [row for row in odometry if row[0] > paused[0] + 0.001]
    assert len(resumed) >= 2 and resumed[-1][0] - resumed[0][0] >= DWELL
    assert all(abs(row[4]) <= STOP_SPEED for row in resumed[1:])
    travel = max(math.dist(paused[2:4], row[2:4]) for row in after_latch)
    assert travel <= STOP_SPEED * DWELL
    observed_wall = resumed[1][1] - paused[1]
    total_wall = resumed[1][1] - fault
    active_wall_min = total_wall - pause_wall_max
    active_wall_max = total_wall - pause_wall_min
    return {"latched_pause_wall": paused[1], "pause_latch_from_fault_wall_s": paused[1] - fault,
            "pause_wall_min_s": pause_wall_min, "pause_wall_max_s": pause_wall_max,
            "pause_duration_sim_s": resumed_truth[0] - paused[0],
            "pause_fault_to_settled_odom_total_wall_s": total_wall,
            "pause_fault_to_settled_odom_active_wall_min_s": active_wall_min,
            "pause_fault_to_settled_odom_active_wall_max_s": active_wall_max,
            "latched_pause_to_settled_odom_wall_s": observed_wall,
            "pause_wall_deadline_met": total_wall <= STOP_TIME,
            "pause_active_wall_deadline_met": active_wall_max <= STOP_TIME,
            "pause_sim_to_settled_odom_s": resumed[1][0] - paused[0],
            "latched_pause_ground_travel_m": travel,
            "first_resume_odom_mps": resumed[0][4], "next_resume_odom_mps": resumed[1][4],
            "observed_resumed_sim_s": resumed[-1][0] - resumed[0][0]}


def stopping_metrics(truth, odometry, fault, phase):
    # Each tuple is (sim, wall, x, y, state, zero) for Gazebo and
    # (sim, receipt wall, x, y, vx) for the independent odometry bridge.
    moving = [row for row in odometry if fault - 0.12 <= row[1] <= fault and row[4] >= MOVING_SPEED]
    if not moving:
        raise AssertionError("no nonzero odometry immediately before fault")
    base = max((row for row in truth if row[1] <= fault), key=lambda row: row[1])
    after = [row for row in truth if row[1] >= fault]
    stop_odom = None
    stop_truth = None
    for index, row in enumerate(after):
        window = [v for v in after[index:] if v[0] >= row[0] and v[0] <= row[0] + DWELL + 0.05]
        if len(window) < 4 or window[-1][0] - row[0] < DWELL:
            continue
        if not all(v[5] and math.dist(row[2:4], v[2:4]) <= STOP_SPEED * DWELL for v in window):
            continue
        stop_truth = row
        break
    for index, row in enumerate(odometry):
        if row[1] < fault or abs(row[4]) > STOP_SPEED:
            continue
        settle = [v for v in odometry[index:] if v[0] <= row[0] + DWELL + 0.05]
        if len(settle) >= 4 and settle[-1][0] - row[0] + 1e-9 >= DWELL and all(
            abs(v[4]) <= STOP_SPEED for v in settle
        ):
            stop_odom = row
            break
    if stop_odom is None or stop_truth is None:
        raise AssertionError("both physics pose and odometry must show settling")
    pause_metrics = verify_pause_no_restart(after, odometry, fault) if phase == "pause_resume" else {}
    speed_truth = max(
        math.dist(left[2:4], right[2:4]) / (right[0] - left[0])
        for left, right in zip(truth, truth[1:])
        if right[0] > left[0] and fault - 0.15 < right[1] <= fault
    )
    assert speed_truth >= MOVING_SPEED, speed_truth
    distance = max(math.dist(base[2:4], v[2:4]) for v in after)
    moving_odom = moving[-1]
    odom_distance = max(math.dist(moving_odom[2:4], row[2:4])
                        for row in odometry if row[1] >= fault)
    assert max(distance, odom_distance) <= STOP_DISTANCE, (distance, odom_distance)
    if phase != "pause_resume":
        assert max(stop_truth[1], stop_odom[1]) - fault <= STOP_TIME, (stop_truth, stop_odom)
    return {"pre_fault_odom_mps": moving_odom[4], "pre_fault_gazebo_mps": speed_truth,
            "stop_gazebo_wall_s": stop_truth[1] - fault, "stop_odom_wall_s": stop_odom[1] - fault,
            "post_fault_ground_travel_m": distance, "post_fault_odom_travel_m": odom_distance,
            "final_odom_mps": odometry[-1][4], "status": after[-1][4], **pause_metrics}


def angular_stopping_metrics(truth, odometry, fault):
    moving = [r for r in odometry if fault - 0.12 <= r[1] <= fault
              and r[6] >= ANGULAR_MOVING_SPEED]
    assert moving, "no measured angular odometry before fault"
    pairs = [(left, right) for left, right in zip(truth, truth[1:])
             if right[0] > left[0] and fault - 0.15 < right[1] <= fault]
    assert pairs, "no simulator yaw samples before fault"
    truth_rate = max(abs(right[6] - left[6]) / (right[0] - left[0])
                     for left, right in pairs)
    assert truth_rate >= ANGULAR_MOVING_SPEED, truth_rate
    base = max((r for r in truth if r[1] <= fault), key=lambda r: r[1])
    after = [r for r in truth if r[1] >= fault]
    stop_truth = next((
        row for index, row in enumerate(after)
        if (window := [v for v in after[index:]
                       if row[0] <= v[0] <= row[0] + DWELL + 0.05])
        and len(window) >= 4 and window[-1][0] - row[0] + 1e-9 >= DWELL
        and all(v[5] and abs(v[6] - row[6]) <= ANGULAR_STOP_SPEED * DWELL
                for v in window)
    ), None)
    stop_odom = next((
        row for index, row in enumerate(odometry)
        if row[1] >= fault and abs(row[6]) <= ANGULAR_STOP_SPEED
        and (window := [v for v in odometry[index:]
                       if row[0] <= v[0] <= row[0] + DWELL + 0.05])
        and len(window) >= 4 and window[-1][0] - row[0] + 1e-9 >= DWELL
        and all(abs(v[6]) <= ANGULAR_STOP_SPEED for v in window)
    ), None)
    assert stop_truth is not None and stop_odom is not None, "yaw did not settle in both streams"
    ground_rotation = max(abs(row[6] - base[6]) for row in after)
    odom_rotation = max(abs(row[5] - moving[-1][5])
                        for row in odometry if row[1] >= fault)
    assert max(ground_rotation, odom_rotation) <= ANGULAR_STOP_ROTATION
    ground_wall = stop_truth[1] - fault
    odom_wall = stop_odom[1] - fault
    assert max(ground_wall, odom_wall) <= STOP_TIME, (ground_wall, odom_wall)
    return {"pre_fault_odom_radps": moving[-1][6], "pre_fault_gazebo_radps": truth_rate,
            "stop_gazebo_wall_s": ground_wall, "stop_odom_wall_s": odom_wall,
            "post_fault_ground_rotation_rad": ground_rotation,
            "post_fault_odom_rotation_rad": odom_rotation,
            "final_odom_radps": odometry[-1][6], "status": after[-1][4]}


def envelope_stopping_metrics(truth, odometry, fault, mode):
    """Require both measured axes to settle for a negative spin or a short arc."""
    moving = [r for r in odometry if fault - 0.12 <= r[1] <= fault
              and (r[6] <= -ANGULAR_MOVING_SPEED if mode == "reverse_yaw"
                   else r[4] >= MOVING_SPEED and r[6] >= ANGULAR_MOVING_SPEED)]
    assert moving, "odometry did not show both required pre-fault components"
    pairs = [(left, right) for left, right in zip(truth, truth[1:])
             if right[0] > left[0] and fault - 0.15 < right[1] <= fault]
    assert pairs, "missing pre-fault Gazebo pose intervals"
    rates = [((right[6] - left[6]) / (right[0] - left[0]),
              math.dist(left[2:4], right[2:4]) / (right[0] - left[0]))
             for left, right in pairs]
    if mode == "reverse_yaw":
        assert min(rate[0] for rate in rates) <= -ANGULAR_MOVING_SPEED, rates
    else:
        assert any(yaw >= ANGULAR_MOVING_SPEED and xy >= MOVING_SPEED
                   for yaw, xy in rates), rates
    base = max((r for r in truth if r[1] <= fault), key=lambda r: r[1])
    after = [r for r in truth if r[1] >= fault]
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
        "both linear and angular motion must settle in odometry and Gazebo"
    )
    distance = max(math.dist(base[2:4], r[2:4]) for r in after)
    odom_distance = max(math.dist(moving[-1][2:4], r[2:4])
                        for r in odometry if r[1] >= fault)
    rotation = max(abs(r[6] - base[6]) for r in after)
    odom_rotation = max(abs(r[5] - moving[-1][5])
                        for r in odometry if r[1] >= fault)
    assert max(distance, odom_distance) <= STOP_DISTANCE
    assert max(rotation, odom_rotation) <= ANGULAR_STOP_ROTATION
    ground_wall = stop_truth[1] - fault
    odom_wall = stop_odom[1] - fault
    assert max(ground_wall, odom_wall) <= STOP_TIME
    return {"pre_fault_odom_mps": moving[-1][4], "pre_fault_odom_radps": moving[-1][6],
            "pre_fault_gazebo_mps": max(rate[1] for rate in rates),
            "pre_fault_gazebo_radps": min(rate[0] for rate in rates)
            if mode == "reverse_yaw" else max(rate[0] for rate in rates),
            "stop_gazebo_wall_s": ground_wall, "stop_odom_wall_s": odom_wall,
            "post_fault_ground_travel_m": distance,
            "post_fault_odom_travel_m": odom_distance,
            "post_fault_ground_rotation_rad": rotation,
            "post_fault_odom_rotation_rad": odom_rotation,
            "final_odom_mps": odometry[-1][4], "final_odom_radps": odometry[-1][6],
            "status": after[-1][4]}


def probe(phase, directory, preflight):
    moving_phase = phase not in ("empty_scan", "preflight")
    if moving_phase and (not preflight or json.loads(preflight.read_text()) != simulator_fingerprint()):
        raise RuntimeError("matching simulator preflight evidence is required")
    world = "baseline" if phase == "empty_scan" else "motion_safety_fixture"
    directory.mkdir(parents=True, exist_ok=True)
    status_log = directory / "watchdog.log"
    launch_log = directory / "launch.log"
    odometry, scans, output = [], [], []
    with ExitStack() as stack:
        launch = process(stack, launch_log, "timeout", "-k", "6s", "-s", "INT", "40s",
                         "ros2", "launch", "robot_aplus_simulation", "simulation.launch.py",
                         "gui:=false", f"world:={world}")
        process(stack, status_log, "gz", "topic", "-e", "-t", STATUS)
        # No command bridge here. Read-only odometry survives a primary bridge SIGKILL.
        process(stack, directory / "odometry_bridge.log", "ros2", "run", "ros_gz_bridge",
                "parameter_bridge", f"{ODOM}@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                "--ros-args", "-r", f"{ODOM}:=/qualification/odometry")
        gazebo = GazeboNode()
        requests = stack.enter_context(ThreadPoolExecutor(max_workers=1))
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("motion_safety_probe")
        stack.callback(node.destroy_node)
        node.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
        node.create_subscription(Twist, "/cmd_vel",
                                 lambda m: output.append((monotonic(), m.linear.x, m.angular.z)), 30)
        node.create_subscription(Odometry, "/qualification/odometry",
                                 lambda m: odometry.append(pose_sample(m)), qos_profile_sensor_data)
        goals = node.create_publisher(PoseStamped, "/goal_pose", 1)
        publisher = node.create_publisher(TwistStamped, "/cmd_vel_policy", 1)

        last_candidate_stamp = None

        def wait(predicate, seconds, speed=None, stale=None, yaw_rate=0.0):
            nonlocal last_candidate_stamp
            deadline = monotonic() + seconds
            next_send = 0
            while monotonic() < deadline:
                if launch.poll() is not None:
                    raise RuntimeError("simulator exited")
                now = monotonic()
                if speed is not None and now >= next_send:
                    last_candidate_stamp = monotonic_ns() if stale is None else stale
                    candidate(publisher, speed, yaw_rate, last_candidate_stamp)
                    next_send = now + 0.04
                rclpy.spin_once(node, timeout_sec=0.01)
                if predicate():
                    return
            raise TimeoutError(f"deadline for {phase}")

        wait(lambda: len(scans) >= 3 and len(odometry) >= 3, 14)
        scan = scans[-1]
        if phase == "empty_scan":
            assert len(scan.ranges) == 360 and all(v == math.inf for v in scan.ranges)
            config = load_env_config()
            offline = OfflineScan(
                scan.header.frame_id, scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max, scan.angle_max,
            )
            pose, goal = PlanarPose("odom", 0.0, 0.0, 0.0), PlanarGoal("odom", 0.8, 0.0)
            try:
                ScanPreprocessor(config).build(offline, pose, goal)
            except ValueError as error:
                assert "invalid return" in str(error)
            else:
                raise AssertionError("default profile unexpectedly accepted no-return scan")
            sample = ScanPreprocessor(
                config, ScanMount(is_positive_infinity_no_return=True)
            ).build(offline, pose, goal)
            assert sample.observation[:8].tolist() == [1.0] * 8
            assert sample.minimum_range == scan.range_max
            print(json.dumps({"phase": phase, "no_returns": len(scan.ranges),
                              "policy_rays": sample.observation[:8].tolist(),
                              "guard_minimum_m": sample.minimum_range, "pass": True}))
            return

        index = min(range(len(scan.ranges)),
                    key=lambda i: abs(scan.angle_min + i * scan.angle_increment))
        ray_angle = scan.angle_min + index * scan.angle_increment
        expected = 1.1 / math.cos(ray_angle)
        assert all(math.isfinite(v) for v in scan.ranges)
        errors = []
        for i, value in enumerate(scan.ranges):
            angle = scan.angle_min + i * scan.angle_increment
            geometric_range = 1.1 / max(abs(math.cos(angle)), abs(math.sin(angle)))
            errors.append(abs(geometric_range - value))
        assert max(errors) < 0.025
        print(json.dumps({"fixture_front_m": scan.ranges[index], "expected_m": expected,
                          "scan_count": len(scan.ranges), "front_ray_rad": ray_angle,
                          "scan_mae_m": sum(errors) / len(errors),
                          "scan_max_error_m": max(errors)}), flush=True)
        assert not node.get_publishers_info_by_topic("/cmd_vel")
        supervisor = process(stack, directory / "supervisor.log", sys.executable,
                             "-m", "robot_aplus_rl.ros_command_supervisor",
                             "--ros-args", "-p", "laser_inf_is_no_return:=true")
        wait(lambda: bool(output) and any(r[4] == "zero_only" for r in ground_truth(status_log)), 12)
        assert [x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel")] == [
            "command_safety_supervisor"]
        assert [x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel_policy")] == [
            "motion_safety_probe"]
        for topic in (TOPIC, GUARDED):
            listing = command("gz", "topic", "-i", "-t", topic)
            assert len(re.findall(r"tcp://", listing.split("Subscribers", 1)[0])) == 1
        abort_probe = command("gz", "service", "-s", ESTOP, "--reqtype", "gz.msgs.Boolean",
                              "--reptype", "gz.msgs.Boolean", "--timeout", "1500", "--req", "data: false")
        assert "timed out" not in abort_probe.lower()
        probe_ok, probe_response = gazebo.request(
            ESTOP, GazeboBoolean(data=False), GazeboBoolean, GazeboBoolean, 1500
        )
        assert probe_ok and not probe_response.data
        if phase == "preflight":
            latch_stop()
            wait(lambda: any(r[4] == "emergency_stop" and r[5] for r in ground_truth(status_log)), 2)
            assert all(row[1:] == (0.0, 0.0) for row in output)
            (directory / "approved_fixture.json").write_text(json.dumps(simulator_fingerprint()))
            print(json.dumps({"phase": phase, "pass": True}), flush=True)
            return

        mode = ("reverse_yaw" if phase.startswith("reverse_yaw_") else
                "arc" if phase.startswith("arc_") else
                "angular" if phase.startswith("angular_") else "forward")
        fault_kind = phase.removeprefix(mode + "_") if mode != "forward" else phase
        linear_pulse = ARC_LINEAR_PULSE if mode == "arc" else (
            0.0 if mode in ("angular", "reverse_yaw") else PULSE
        )
        yaw_pulse = (REVERSE_YAW_PULSE if mode == "reverse_yaw" else
                     ARC_ANGULAR_PULSE if mode == "arc" else
                     ANGULAR_PULSE if mode == "angular" else 0.0)
        is_angular = mode == "angular"
        goal = PoseStamped()
        goal.header.frame_id = "odom"
        goal.pose.position.x = 0.8
        goal.pose.orientation.w = 1.0
        goals.publish(goal)
        arm = node.create_client(Trigger, "/policy_safety/arm")
        assert arm.wait_for_service(timeout_sec=2)
        ready_at = monotonic()
        wait(lambda: monotonic() - ready_at >= 0.20, 0.40, speed=0.0)
        for _ in range(4):
            goals.publish(goal)
            result = arm.call_async(Trigger.Request())
            wait(result.done, 2, speed=0.0)
            if result.result().success:
                break
            ready_at = monotonic()
            wait(lambda: monotonic() - ready_at >= 0.12, 0.25, speed=0.0)
        else:
            raise AssertionError("supervisor refused fresh sensor re-arm")
        goals.publish(goal)
        # Independent process deadline and simulator-side lease/envelope both remain active.
        process(stack, directory / "external_abort.log", "bash", "-c",
                'sleep 4; exec gz service -s "$1" --reqtype gz.msgs.Boolean '
                '--reptype gz.msgs.Boolean --timeout 1500 --req "data: true"', "abort", ESTOP)
        stack.callback(latch_stop)
        arm_started = monotonic()
        arm_ok, arm_response = gazebo.request(
            ARM, GazeboBoolean(data=True), GazeboBoolean, GazeboBoolean, 1500
        )
        (directory / "gazebo_arm_request.json").write_text(json.dumps({
            "started_wall": arm_started, "finished_wall": monotonic(),
            "transport_ok": arm_ok, "armed": arm_response.data,
        }))
        assert arm_ok and arm_response.data, "simulator refused qualification arm"
        try:
            wait(lambda: bool(odometry) and len(output) >= 2
                 and ((odometry[-1][6] <= -0.03 and output[-1][2] < 0)
                      if mode == "reverse_yaw" else
                      (odometry[-1][4] >= 0.012 and odometry[-1][6] >= 0.025
                       and output[-1][1] > 0 and output[-1][2] > 0)
                      if mode == "arc" else
                      (odometry[-1][6] >= 0.03 and output[-1][2] > 0)
                      if mode == "angular" else
                      (odometry[-1][4] >= 0.014 and output[-1][1] > 0)),
                 1.35, speed=linear_pulse, yaw_rate=yaw_pulse)
            # Keep a nonzero pulse long enough for the independent pose stream to sample it.
            stale = last_candidate_stamp
            start = monotonic()
            wait(lambda: monotonic() - start >= 0.16, 0.35,
                 speed=linear_pulse, yaw_rate=yaw_pulse)
            reason_offset = (directory / "supervisor.log").stat().st_size
            fault = monotonic()
            if fault_kind == "supervisor_loss":
                supervisor.kill()
            elif fault_kind == "bridge_loss":
                pid = int(re.search(r"\[parameter_bridge-\d+\]: process started with pid \[(\d+)\]",
                                    launch_log.read_text())[1])
                os.kill(pid, signal.SIGKILL)
            elif fault_kind == "emergency_stop":
                abort = requests.submit(
                    gazebo.request, ESTOP, GazeboBoolean(data=True),
                    GazeboBoolean, GazeboBoolean, 1500,
                )
                wait(lambda: any(r[4] == "emergency_stop" for r in ground_truth(status_log)),
                     1.0, speed=linear_pulse, yaw_rate=yaw_pulse)
                abort_ok, abort_response = abort.result(timeout=2)
                assert abort_ok and abort_response.data
                (directory / "fault_request.json").write_text(json.dumps({
                    "kind": "emergency_stop", "started_wall": fault,
                    "finished_wall": monotonic(), "transport_ok": abort_ok,
                }))
            elif fault_kind == "pause_resume":
                pause = requests.submit(
                    gazebo.request, "/world/aplus/control", WorldControl(pause=True),
                    WorldControl, GazeboBoolean, 1500,
                )
                wait(lambda: any(r[4] == "paused" for r in ground_truth(status_log)),
                     1.8, speed=PULSE)
                pause_ok, pause_response = pause.result(timeout=2)
                assert pause_ok and pause_response.data
                (directory / "fault_request.json").write_text(json.dumps({
                    "kind": "pause", "started_wall": fault,
                    "finished_wall": monotonic(), "transport_ok": pause_ok,
                }))
                assert stale is not None
                wait(lambda: monotonic_ns() - stale > 330_000_000, 0.4)
                resume_started = monotonic()
                resume_ok, resume_response = gazebo.request(
                    "/world/aplus/control", WorldControl(pause=False),
                    WorldControl, GazeboBoolean, 1500,
                )
                (directory / "resume_request.json").write_text(json.dumps({
                    "started_wall": resume_started, "finished_wall": monotonic(),
                    "transport_ok": resume_ok,
                }))
                assert resume_ok and resume_response.data
            observe_until = monotonic() + (1.30 if mode != "forward" else 0.90)
            wait(lambda: monotonic() >= observe_until,
                 1.55 if mode != "forward" else 1.15,
                 speed=PULSE if fault_kind == "pause_resume" else None,
                 stale=stale if fault_kind == "pause_resume" else None)
            truth = ground_truth(status_log)
            result = (envelope_stopping_metrics(truth, odometry, fault, mode)
                      if mode in ("reverse_yaw", "arc") else
                      angular_stopping_metrics(truth, odometry, fault)
                      if is_angular else stopping_metrics(truth, odometry, fault, phase))
            if fault_kind == "pause_resume":
                resume_wall = json.loads((directory / "resume_request.json").read_text())["finished_wall"]
                assert all(row[1] == 0 and row[2] == 0
                           for row in output if row[0] >= resume_wall), (
                    "supervisor emitted nonzero after resume"
                )
                assert "command_safety_reason=downstream_stop" in (
                    directory / "supervisor.log"
                ).read_text()[reason_offset:], "pause latch did not disarm ROS supervisor"
            if fault_kind in ("supervisor_loss", "bridge_loss"):
                assert any(row[4] == "expired" and row[5] for row in truth)
            if fault_kind == "candidate_timeout":
                assert result["status"] == "leased", "a fallback stopped the candidate-timeout trial"
                assert all(row[1] == 0 and row[2] == 0
                           for row in output if row[0] >= fault + 0.42)
                reasons = re.findall(
                    r"command_safety_reason=(\w+)",
                    (directory / "supervisor.log").read_text()[reason_offset:],
                )
                assert reasons and reasons[0] == "stale_command", reasons
                result["supervisor_fault_reason"] = reasons[0]
            assert all(0 <= row[1] <= linear_pulse + 1e-9
                       and min(0.0, yaw_pulse) - 1e-9 <= row[2]
                       <= max(0.0, yaw_pulse) + 1e-9 for row in output)
            has_passed = phase != "pause_resume" or result["pause_wall_deadline_met"]
            print(json.dumps({"phase": phase, "pass": has_passed,
                              "fault_wall": fault, **result}), flush=True)
            if not has_passed:
                raise AssertionError("pause/resume exceeded the original 0.85 s wall deadline")
        finally:
            save_rows(directory / "odometry.csv", ("sim", "wall", "x", "y", "vx", "yaw", "yaw_rate"), odometry)
            save_rows(directory / "supervisor_commands.csv", ("wall", "vx", "yaw_rate"), output)
            save_rows(directory / "gazebo_pose.csv",
                      ("sim", "wall", "x", "y", "state", "wheel_targets_zero", "yaw"), ground_truth(status_log))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", required=True, choices=PHASES)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--preflight", type=Path)
    args = parser.parse_args()
    if (os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or not os.environ.get("ROS_DOMAIN_ID") or os.environ.get("ROS_STATIC_PEERS")
            or not os.environ.get("GZ_PARTITION", "").startswith("robot_aplus_qualification_")):
        raise SystemExit("qualification requires a dedicated local ROS domain and Gazebo partition")
    probe(args.phase, args.output, args.preflight)


if __name__ == "__main__":
    main()
