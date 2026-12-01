"""B1a zero-only integration probe. Run with the isolated ROS/Gazebo environment."""

import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
from time import monotonic, monotonic_ns

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

TOPIC = "/model/robot_aplus/cmd_vel"
GUARDED = "/model/robot_aplus/guarded_cmd_vel"
STATUS = "/model/robot_aplus/command_watchdog/status"
ESTOP = "/model/robot_aplus/command_watchdog/estop"
PHASES = ("supervisor_loss", "bridge_loss", "pause", "emergency_stop")


def command(*args):
    result = subprocess.run(args, text=True, capture_output=True, timeout=6, check=True)
    print(result.stdout.strip(), flush=True)
    return result.stdout


def process(stack, path, *args):
    log = stack.enter_context(path.open("w", encoding="utf-8"))
    child = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    stack.callback(stop, child)
    return child


def stop(child):
    # Signal only the process group created for this probe.
    try:
        os.killpg(child.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        child.wait(timeout=7)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid, signal.SIGKILL)
        child.wait(timeout=3)


def service(name, req_type, resp_type, data, expected):
    output = command("gz", "service", "-s", name, "--reqtype", req_type,
                     "--reptype", resp_type, "--timeout", "2000", "--req", data)
    if expected not in output:
        raise RuntimeError(f"service did not acknowledge {name}")


def simulator_position():
    output = command("gz", "model", "-m", "robot_aplus", "--pose")
    match = re.search(r"Pose[^\n]+:\s*\[([^\]]+)\]", output)
    if not match:
        raise RuntimeError("Gazebo did not return the robot pose")
    return tuple(map(float, match[1].split()))


def run(phase, directory):
    directory.mkdir(parents=True, exist_ok=True)
    status_log = directory / "watchdog.log"
    launch_log = directory / "launch.log"
    cmd_log = directory / "gazebo-command.log"
    with ExitStack() as stack:
        launch = process(stack, launch_log, "timeout", "-k", "6s", "-s", "INT", "40s",
                         "ros2", "launch", "robot_aplus_simulation", "simulation.launch.py",
                         "gui:=false", "world:=baseline")
        process(stack, status_log, "gz", "topic", "-e", "-t", STATUS)
        process(stack, cmd_log, "gz", "topic", "-e", "-t", TOPIC)
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("zero_command_probe")
        stack.callback(node.destroy_node)
        proposal = node.create_publisher(TwistStamped, "/cmd_vel_policy", 1)
        ros_commands, odometry, scans = [], [], []
        node.create_subscription(Twist, "/cmd_vel", ros_commands.append, 30)
        node.create_subscription(Odometry, "/odom", odometry.append, qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)

        def poll(predicate, seconds):
            deadline = monotonic() + seconds
            while monotonic() < deadline:
                if predicate():
                    return
                if launch.poll() is not None:
                    raise RuntimeError(f"Gazebo launch exited with {launch.returncode}")
                rclpy.spin_once(node, timeout_sec=0.05)
            raise RuntimeError(f"deadline in {phase}")

        def watchdog(state):
            return f'{state} wheel_targets_zero=true' in status_log.read_text(encoding="utf-8")

        # Let rendering and simulated sensor publication stabilize before issuing the first lease.
        poll(lambda: len(odometry) >= 3 and len(scans) >= 3, 18)
        assert node.get_publishers_info_by_topic("/cmd_vel") == []
        supervisor = process(stack, directory / "supervisor.log", sys.executable,
                             "-m", "robot_aplus_rl.ros_command_supervisor")
        poll(lambda: watchdog("zero_only") and len(ros_commands) >= 3 and len(odometry) >= 3, 18)
        poll(lambda: "linear {" in cmd_log.read_text(encoding="utf-8"), 3)
        scan_sample = scans[-1]
        print(json.dumps({"scan_samples": len(scan_sample.ranges),
                          "scan_finite": sum(map(math.isfinite, scan_sample.ranges)),
                          "scan_positive_infinity": sum(v == math.inf for v in scan_sample.ranges),
                          "scan_frame": scan_sample.header.frame_id}), flush=True)
        owners = node.get_publishers_info_by_topic("/cmd_vel")
        candidates = node.get_publishers_info_by_topic("/cmd_vel_policy")
        assert [(entry.node_name, entry.topic_type) for entry in owners] == [
            ("command_safety_supervisor", "geometry_msgs/msg/Twist")
        ]
        assert [entry.node_name for entry in candidates] == ["zero_command_probe"]
        route = {}
        for topic in (TOPIC, GUARDED):
            route[topic] = command("gz", "topic", "-i", "-t", topic)
            publishers = route[topic].split("Subscribers", 1)[0]
            assert len(re.findall(r"tcp://", publishers)) == 1, route
            assert "gz.msgs.Twist" in publishers
        print(json.dumps({"phase": phase, "ros_final_publisher": owners[0].node_name,
                          "gz_route": route}), flush=True)

        arm = node.create_client(Trigger, "/policy_safety/arm")
        assert arm.wait_for_service(timeout_sec=2)
        result = arm.call_async(Trigger.Request())
        poll(result.done, 2)
        assert result.result().success
        # Deliberate invalid frame and stale proposal, both with physically zero Twist.
        for frame, age_ns in (("invalid_frame", 0), ("base_link", 1_000_000_000)):
            msg = TwistStamped()
            msg.header.frame_id = frame
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(monotonic_ns() - age_ns, 10**9)
            proposal.publish(msg)
            count = len(ros_commands)
            poll(lambda: len(ros_commands) >= count + 3, 2)
        gazebo_before = simulator_position()
        position_before = odometry[-1].pose.pose.position
        before_odom = len(odometry)
        fault_log_offset = status_log.stat().st_size
        start = monotonic()
        if phase == "supervisor_loss":
            supervisor.kill()
            supervisor.wait(timeout=3)
            poll(lambda: watchdog("expired"), 4)
        elif phase == "bridge_loss":
            text = launch_log.read_text(encoding="utf-8")
            bridge = int(re.search(r"\[parameter_bridge-\d+\]: process started with pid \[(\d+)\]", text)[1])
            os.kill(bridge, signal.SIGKILL)
            poll(lambda: watchdog("expired"), 4)
        elif phase == "pause":
            service("/world/aplus/control", "gz.msgs.WorldControl", "gz.msgs.Boolean",
                    "pause: true", "data: true")
            poll(lambda: watchdog("paused"), 4)
            service("/world/aplus/control", "gz.msgs.WorldControl", "gz.msgs.Boolean",
                    "pause: false", "data: true")
            poll(lambda: len(odometry) > before_odom + 3, 4)
            poll(lambda: 'paused wheel_targets_zero=true' in
                 status_log.read_text(encoding="utf-8")[fault_log_offset:], 4)
        else:
            estop = node.create_client(Trigger, "/policy_safety/emergency_stop")
            assert estop.wait_for_service(timeout_sec=2)
            result = estop.call_async(Trigger.Request())
            poll(result.done, 2)
            assert result.result().success
            service(ESTOP, "gz.msgs.Boolean", "gz.msgs.Boolean", "data: true", "data: true")
            poll(lambda: watchdog("emergency_stop"), 4)

        if phase != "bridge_loss":
            previous = len(odometry)
            poll(lambda: len(odometry) > previous + 3, 4)
        # ROS odometry is unavailable after bridge loss. Query simulator pose independently.
        gazebo_after = simulator_position()
        gazebo_displacement = math.dist(gazebo_before[:2], gazebo_after[:2])
        assert gazebo_displacement < 0.01, gazebo_displacement
        final = odometry[-1].pose.pose.position
        displacement = math.hypot(final.x - position_before.x, final.y - position_before.y)
        assert displacement < 0.01, displacement
        assert all(
            not any((m.linear.x, m.linear.y, m.linear.z, m.angular.x, m.angular.y, m.angular.z))
            for m in ros_commands
        )
        print(json.dumps({"phase": phase, "pass": True, "ros_zero_samples": len(ros_commands),
                          "odom_samples": len(odometry), "odom_xy_delta_m": displacement,
                          "fault_check_wall_s": round(monotonic() - start, 3),
                          "gazebo_pose_xy_delta_m": gazebo_displacement}), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", choices=PHASES, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if (os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or not os.environ.get("GZ_PARTITION", "").startswith("robot_aplus_b1a_")
            or not os.environ.get("ROS_DOMAIN_ID") or os.environ.get("ROS_STATIC_PEERS")):
        raise SystemExit("isolated ROS and Gazebo discovery is required")
    run(args.phase, args.output)


if __name__ == "__main__":
    main()
