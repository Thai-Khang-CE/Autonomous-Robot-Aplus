"""Zero-command Gazebo reset and real ROS supervisor re-arm probe."""

import argparse
from contextlib import ExitStack
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from time import monotonic

from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from gz.msgs10.clock_pb2 import Clock as GazeboClock
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robot_aplus_rl.command_supervisor import COMMAND_FRAME, FINAL_TOPIC, POLICY_TOPIC
from verify_gazebo_command_path import process, stop

WORLD_CLOCK = "/world/aplus/clock"
WATCHDOG = "/model/robot_aplus/command_watchdog/status"


def seconds(stamp):
    return stamp.sec + (stamp.nsec if hasattr(stamp, "nsec") else stamp.nanosec) / 1e9


def process_resources(launch_log: Path, previous):
    if not launch_log.exists():
        return None, previous
    match = re.search(r"\[gz-1\]: process started with pid \[(\d+)\]",
                      launch_log.read_text(errors="replace"))
    if match is None:
        return None, previous
    pid = int(match.group(1))
    proc = Path(f"/proc/{pid}")
    if not proc.exists():
        return None, previous
    fields = (proc / "stat").read_text().rsplit(")", 1)[1].split()
    cpu_ticks = int(fields[11]) + int(fields[12])
    wait_ns = 0
    for task in (proc / "task").iterdir():
        try:
            wait_ns += int((task / "schedstat").read_text().split()[1])
        except (FileNotFoundError, IndexError):
            continue
    now = monotonic()
    cpu_pct = None if previous is None else (
        100 * (cpu_ticks - previous[1]) /
        (os.sysconf("SC_CLK_TCK") * (now - previous[0]))
    )
    mem_available = next(
        int(line.split()[1]) for line in Path("/proc/meminfo").read_text().splitlines()
        if line.startswith("MemAvailable:")
    )
    pressure = Path("/proc/pressure/cpu").read_text().splitlines()[0]
    cpu_psi = float(re.search(r"avg10=([0-9.]+)", pressure).group(1))
    return (now, pid, int(fields[19]), cpu_ticks, int(fields[21]),
            int(fields[17]), wait_ns, cpu_pct, mem_available, cpu_psi), (now, cpu_ticks)


def run(output: Path, reset_mode: str):
    if (os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or not os.environ.get("ROS_DOMAIN_ID")
            or not os.environ.get("GZ_PARTITION", "").startswith("robot_aplus_qualification_")):
        raise RuntimeError("isolated local ROS domain and Gazebo partition required")
    output.mkdir(parents=True, exist_ok=False)
    events = []
    clocks = []
    world_stats = []
    resources = []
    commands = []
    topology = []
    current = {"ros_clock": None, "gz_clock": None, "gz_previous": None,
               "gz_epoch": 0, "scan": 0, "odom": 0, "watchdog": None,
               "watchdog_at": None, "candidate_enabled": True}
    def save_trace():
        with (output / "clock.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(("wall_monotonic", "source", "sim_seconds", "gz_epoch"))
            writer.writerows(clocks)
        with (output / "final_commands.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(("wall_monotonic", "linear_mps", "angular_radps"))
            writer.writerows(commands)
        (output / "topology.json").write_text(json.dumps(topology, indent=2))
        (output / "events.json").write_text(json.dumps(events, indent=2))
        with (output / "world_stats.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(("wall_monotonic", "sim_seconds", "real_seconds", "rtf",
                             "paused", "iterations", "model_count"))
            writer.writerows(world_stats)
        with (output / "resources.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(("wall_monotonic", "gz_pid", "pid_start_ticks", "cpu_ticks",
                             "rss_pages", "threads", "sched_wait_ns", "cpu_pct_one_core",
                             "mem_available_kb", "cpu_psi_some_avg10"))
            writer.writerows(resources)

    with ExitStack() as stack:
        stack.callback(save_trace)
        gazebo = GazeboNode()

        def on_gazebo_clock(message):
            wall = monotonic()
            sim = seconds(message.sim)
            previous = current["gz_previous"]
            if previous is not None and sim < previous:
                current["gz_epoch"] += 1
                events.append(("gz_epoch", wall, sim, current["gz_epoch"]))
            current["gz_previous"] = sim
            current["gz_clock"] = sim
            clocks.append((wall, "gz_world", sim, current["gz_epoch"]))
        assert gazebo.subscribe(GazeboClock, WORLD_CLOCK, on_gazebo_clock)
        stack.callback(lambda: gazebo.unsubscribe(WORLD_CLOCK))
        assert gazebo.subscribe(WorldStatistics, "/world/aplus/stats", lambda message:
            world_stats.append((monotonic(), seconds(message.sim_time),
                                seconds(message.real_time), message.real_time_factor,
                                message.paused, message.iterations, message.model_count)))
        stack.callback(lambda: gazebo.unsubscribe("/world/aplus/stats"))
        assert len(gazebo.topic_info(WORLD_CLOCK)[0]) == 0
        launch = process(stack, output / "launch.log", "timeout", "-k", "6s",
                         "-s", "INT", "65s", "ros2", "launch",
                         "robot_aplus_simulation", "simulation.launch.py",
                         "gui:=false", "world:=motion_safety_fixture",
                         "isolated_scan_bridge:=true", "spawn_robot:=false")
        events.append(("launch", monotonic(), launch.pid, 0))
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("clock_rearm_probe")
        stack.callback(node.destroy_node)

        def on_final(message):
            wall = monotonic()
            linear, angular = message.linear.x, message.angular.z
            commands.append((wall, linear, angular))
            if linear != 0.0 or angular != 0.0:
                raise AssertionError("nonzero final command during zero-only probe")

        def on_ros_clock(message):
            sim = seconds(message.clock)
            current["ros_clock"] = sim
            clocks.append((monotonic(), "ros", sim, current["gz_epoch"]))

        node.create_subscription(Twist, FINAL_TOPIC, on_final, 10)
        node.create_subscription(RosClock, "/clock", on_ros_clock, qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/scan",
                                 lambda _: current.__setitem__("scan", current["scan"] + 1),
                                 qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom",
                                 lambda _: current.__setitem__("odom", current["odom"] + 1),
                                 qos_profile_sensor_data)
        def on_watchdog(message):
            state = message.data.split(" ", 1)[0]
            if state != current["watchdog"]:
                events.append(("watchdog_state", monotonic(), state, current["gz_epoch"]))
            current["watchdog"] = state
            current["watchdog_at"] = monotonic()
        node.create_subscription(String, WATCHDOG, on_watchdog, 10)
        candidate = node.create_publisher(TwistStamped, POLICY_TOPIC, 1)
        goal = node.create_publisher(PoseStamped, "/goal_pose", 1)
        arm = node.create_client(Trigger, "/policy_safety/arm")
        next_publish = 0.0
        next_resource = 0.0
        previous_resource = None

        def spin_once():
            nonlocal next_publish, next_resource, previous_resource
            now = monotonic()
            if now >= next_resource:
                sample, previous_resource = process_resources(output / "launch.log", previous_resource)
                if sample is not None:
                    resources.append(sample)
                next_resource = now + 0.1
            if now >= next_publish:
                message = TwistStamped()
                message.header.frame_id = COMMAND_FRAME
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(
                    int(now * 1e9), 1_000_000_000
                )
                if current["candidate_enabled"]:
                    candidate.publish(message)
                target = PoseStamped()
                target.header.frame_id = "odom"
                target.pose.position.x = 0.8
                target.pose.orientation.w = 1.0
                goal.publish(target)
                next_publish = now + 0.05
            rclpy.spin_once(node, timeout_sec=0.01)
            if len(topology) == 0 or now - topology[-1]["wall"] >= 0.5:
                topology.append({
                    "wall": now, "gz_epoch": current["gz_epoch"],
                    "ros_clock_publishers": [
                        {"name": x.node_name, "gid": bytes(x.endpoint_gid).hex()}
                        for x in node.get_publishers_info_by_topic("/clock")
                    ],
                    "gz_world_clock_publishers": len(gazebo.topic_info(WORLD_CLOCK)[0]),
                    "gz_watchdog_publishers": len(gazebo.topic_info(WATCHDOG)[0]),
                    "gz_guarded_publishers": len(gazebo.topic_info(
                        "/model/robot_aplus/guarded_cmd_vel")[0]),
                    "gz_odom_publishers": len(gazebo.topic_info(
                        "/model/robot_aplus/odometry")[0]),
                    "cmd_vel_publishers": [
                        x.node_name for x in node.get_publishers_info_by_topic(FINAL_TOPIC)
                    ],
                    "policy_publishers": node.count_publishers(POLICY_TOPIC),
                    "watchdog": current["watchdog"],
                    "ros_sim": current["ros_clock"], "gz_sim": current["gz_clock"],
                })
            if launch.poll() is not None:
                raise RuntimeError("Gazebo launch exited")

        def wait(predicate, limit, label):
            deadline = monotonic() + limit
            while monotonic() < deadline:
                spin_once()
                if predicate():
                    events.append((label, monotonic(), current["ros_clock"], current["gz_epoch"]))
                    return
            raise TimeoutError(label)

        wait(lambda: current["ros_clock"] is not None
             and node.count_publishers("/clock") == 1
             and len(gazebo.topic_info(WORLD_CLOCK)[0]) == 1, 30, "clock_ready")
        assert not node.get_publishers_info_by_topic(FINAL_TOPIC)
        assert len(gazebo.topic_info(WATCHDOG)[0]) == 0

        def list_models(label):
            result = subprocess.run(("gz", "model", "--list"), capture_output=True,
                                    text=True, timeout=6, check=False)
            (output / (label + "_models.txt")).write_text(
                f"returncode={result.returncode}\nstdout={result.stdout}\nstderr={result.stderr}\n"
            )
            if result.returncode != 0:
                raise RuntimeError(label + " model list failed")
            return result.stdout

        def spawn_robot(label):
            assert "robot_aplus" not in list_models(label + "_before")
            started = monotonic()
            child = process(stack, output / (label + "_spawn.log"), "ros2", "run",
                            "ros_gz_sim", "create", "-world", "aplus", "-name",
                            "robot_aplus", "-topic", "robot_description",
                            "-x", "0", "-y", "0", "-z", "0.005")
            events.append((label + "_spawn_requested", started, child.pid, current["gz_epoch"]))
            wait(lambda: len(gazebo.topic_info(WATCHDOG)[0]) == 1
                 and len(gazebo.topic_info("/model/robot_aplus/guarded_cmd_vel")[0]) == 1
                 and current["watchdog_at"] is not None
                 and current["watchdog_at"] > started
                 and current["watchdog"] == "awaiting_command", 15,
                 label + "_watchdog_ready")
            # Keep blocking model queries out of the latency-sensitive startup.
            # Publisher and fresh status checks prove the new plugin is running.

        def has_stable_world_stats():
            now = monotonic()
            recent = [row for row in world_stats if row[0] >= now - 1.0]
            return (
                len(recent) >= 5 and recent[0][0] <= now - 0.8
                and recent[-1][1] - recent[0][1] >= 0.5
                and all(not row[4] for row in recent)
                and all(right[0] - left[0] <= 0.25
                        for left, right in zip(recent, recent[1:]))
            )

        def start_supervisor(label):
            child = process(stack, output / (label + "_supervisor.log"),
                            sys.executable, "-m",
                            "robot_aplus_rl.ros_command_supervisor")
            events.append((label + "_supervisor_start", monotonic(), child.pid,
                           current["gz_epoch"]))
            command_count = len(commands)
            wait(lambda: len(commands) >= command_count + 3
                 and arm.service_is_ready()
                 and current["watchdog"] == "zero_only"
                 and current["watchdog_at"] is not None
                 and monotonic() - current["watchdog_at"] <= 0.3
                 and [x.node_name for x in node.get_publishers_info_by_topic(FINAL_TOPIC)]
                 == ["command_safety_supervisor"], 12, label + "_supervisor_ready")
            return child

        spawn_robot("initial")
        wait(lambda: current["scan"] >= 3 and current["odom"] >= 3, 15, "sim_ready")
        wait(has_stable_world_stats, 15, "initial_world_stable")
        supervisor = start_supervisor("initial")

        def request_arm(label):
            future = arm.call_async(Trigger.Request())
            wait(lambda: future.done(), 5, label)
            result = future.result()
            events.append((label + "_result", monotonic(), bool(result.success),
                           current["gz_epoch"]))
            return result.success

        # One valid zero-only arm establishes that the real ROS service and sensor route work.
        accepted = False
        for attempt in range(30):
            accepted = request_arm("initial_arm_" + str(attempt))
            if accepted:
                break
            retry_at = monotonic() + 0.2
            while monotonic() < retry_at:
                spin_once()
        if not accepted:
            raise AssertionError("initial zero-only arm never accepted")
        previous_epoch_candidate_at = monotonic()
        wait(lambda: len(commands) >= 10, 2, "zero_only_armed")
        assert len(node.get_publishers_info_by_topic("/clock")) == 1
        assert len(gazebo.topic_info(WORLD_CLOCK)[0]) == 1
        with ThreadPoolExecutor(max_workers=1) as requests:
            events.append(("reset_requested", monotonic(), current["gz_clock"], current["gz_epoch"]))
            future = requests.submit(
                subprocess.run,
                ["gz", "service", "-s", "/world/aplus/control",
                 "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "10000", "--req",
                 "reset { all: true }" if reset_mode == "all"
                 else "reset { time_only: true }"],
                capture_output=True, text=True, timeout=12, check=False,
            )
            wait(lambda: current["gz_epoch"] >= 1, 15, "reset_seen")
            while not future.done():
                spin_once()
            result = future.result()
            (output / "reset_service.txt").write_text(
                f"returncode={result.returncode}\nstdout={result.stdout}\nstderr={result.stderr}\n"
            )
        # The old arm is invalid. The first attempt may fail because downstream is still resetting.
        after_reset = request_arm("post_reset_arm")
        events.append(("post_reset_initial_authorization", monotonic(), after_reset,
                       current["gz_epoch"]))
        assert not after_reset, "reset must reject immediate arm"
        wait(lambda: len(gazebo.topic_info(WATCHDOG)[0]) == 0
             and len(gazebo.topic_info("/model/robot_aplus/guarded_cmd_vel")[0]) == 0,
             6, "old_watchdog_removed")
        assert "robot_aplus" not in list_models("post_reset"), "old model survived reset"
        events.append(("old_model_removed", monotonic(), current["gz_clock"],
                       current["gz_epoch"]))
        stop(supervisor)
        events.append(("old_supervisor_stopped", monotonic(), supervisor.pid,
                       current["gz_epoch"]))
        wait(lambda: not node.get_publishers_info_by_topic(FINAL_TOPIC),
             6, "old_final_owner_gone")
        scan_before, odom_before = current["scan"], current["odom"]
        spawn_robot("recovered")
        wait(lambda: current["scan"] > scan_before + 2
             and current["odom"] > odom_before + 2, 12, "fresh_sensor_after_respawn")
        wait(has_stable_world_stats, 15, "recovered_world_stable")
        recovered_supervisor = start_supervisor("recovered")
        rearmed = False
        for attempt in range(30):
            rearmed = request_arm("rearm_new_epoch_" + str(attempt))
            if rearmed:
                break
            retry_at = monotonic() + 0.2
            while monotonic() < retry_at:
                spin_once()
        events.append(("new_epoch_rearm", monotonic(), rearmed, current["gz_epoch"]))
        if not rearmed:
            raise AssertionError("new epoch re-arm was not accepted")
        current["candidate_enabled"] = False
        for _ in range(10):
            spin_once()
        stale = TwistStamped()
        stale.header.frame_id = COMMAND_FRAME
        stale.header.stamp.sec, stale.header.stamp.nanosec = divmod(
            int(previous_epoch_candidate_at * 1e9), 1_000_000_000
        )
        reason_offset = (output / "recovered_supervisor.log").stat().st_size
        candidate.publish(stale)
        events.append(("stale_candidate_sent", monotonic(),
                       previous_epoch_candidate_at, current["gz_epoch"]))
        wait(lambda: "command_safety_reason=stale_command" in
             (output / "recovered_supervisor.log").read_text(errors="replace")[reason_offset:],
             2, "stale_candidate_rejected")
        current["candidate_enabled"] = True
        events.append(("fresh_zero_candidate_resumed", monotonic(),
                       current["ros_clock"], current["gz_epoch"]))
        for _ in range(100):
            spin_once()
        assert all(linear == angular == 0.0 for _, linear, angular in commands)
        assert all(row["gz_world_clock_publishers"] == 1 for row in topology if row["gz_sim"] is not None)
        assert all(len(row["ros_clock_publishers"]) == 1 for row in topology if row["ros_sim"] is not None)
        assert all(len(row["cmd_vel_publishers"]) <= 1 for row in topology)
        assert all(name in ("_NODE_NAME_UNKNOWN_", "command_safety_supervisor")
                   for row in topology for name in row["cmd_vel_publishers"])
        assert recovered_supervisor.poll() is None
        events.append(("trace_end", monotonic(), current["ros_clock"], current["gz_epoch"]))
    with (output / "clock.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("wall_monotonic", "source", "sim_seconds", "gz_epoch"))
        writer.writerows(clocks)
    with (output / "final_commands.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("wall_monotonic", "linear_mps", "angular_radps"))
        writer.writerows(commands)
    (output / "topology.json").write_text(json.dumps(topology, indent=2))
    (output / "events.json").write_text(json.dumps(events, indent=2))
    summary = {"reset_mode": reset_mode,
               "initial_arm": accepted, "post_reset_arm": after_reset,
               "new_epoch_rearm": rearmed,
               "gazebo_epoch": current["gz_epoch"], "commands": len(commands),
               "nonzero_commands": sum(v != 0.0 or w != 0.0 for _, v, w in commands),
               "ros_clock_publishers_max": max(len(x["ros_clock_publishers"]) for x in topology),
               "gazebo_clock_publishers_max": max(x["gz_world_clock_publishers"] for x in topology)}
    (output / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary), flush=True)
    if not rearmed:
        raise AssertionError("new epoch re-arm was not accepted")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--reset-mode", choices=("all", "time_only"), required=True)
    args = parser.parse_args()
    run(args.output, args.reset_mode)
