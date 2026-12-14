"""Capture ROS and Gazebo clock sources in a zero-command simulation fixture."""

import argparse
from contextlib import ExitStack
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import math
import os
from pathlib import Path
from queue import SimpleQueue
import re
import subprocess
from time import monotonic

from gz.msgs10.clock_pb2 import Clock as GazeboClock
from gz.msgs10.stringmsg_pb2 import StringMsg as GazeboString
from gz.msgs10.boolean_pb2 import Boolean as GazeboBoolean
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node as GazeboNode
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock as RosClock

from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs
from verify_gazebo_command_path import process, stop

WORLD_CLOCK = "/world/aplus/clock"
ROOT_CLOCK = "/clock"
WATCHDOG = "/model/robot_aplus/command_watchdog/status"


def gazebo_process_identity(log_path: Path):
    if not log_path.exists():
        return None
    match = re.search(r"\[gz-1\]: process started with pid \[(\d+)\]", log_path.read_text(errors="replace"))
    if match is None:
        return None
    pid = int(match.group(1))
    proc_stat = Path(f"/proc/{pid}/stat")
    if not proc_stat.exists():
        return {"pid": pid, "alive": False, "start_ticks": None}
    fields = proc_stat.read_text().rsplit(")", 1)[1].split()
    return {"pid": pid, "alive": True, "start_ticks": int(fields[19])}


def stamp(message):
    return message.sec + (message.nsec if hasattr(message, "nsec") else message.nanosec) / 1e9


def run(output: Path, duplicate: bool, reset: bool, reset_time_only: bool = False) -> None:
    output.mkdir(parents=True, exist_ok=False)
    if (os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or not os.environ.get("ROS_DOMAIN_ID")
            or not os.environ.get("GZ_PARTITION", "").startswith(
                "robot_aplus_qualification_"
            )):
        raise RuntimeError("requires isolated local ROS domain and Gazebo partition")
    queue = SimpleQueue()
    details_queue = SimpleQueue()
    events = []
    samples = []
    topology = []
    with ExitStack() as stack:
        gazebo = GazeboNode()
        if gazebo.topic_info(WORLD_CLOCK)[0] or gazebo.topic_info(ROOT_CLOCK)[0]:
            raise RuntimeError("clock publisher already exists in isolated Gazebo partition")
        requests = stack.enter_context(ThreadPoolExecutor(max_workers=3))
        def on_gazebo_clock(message, source):
            received = monotonic()
            queue.put((received, "gz:" + source, stamp(message.sim)))
            details_queue.put((received, source, stamp(message.sim),
                               stamp(message.real), stamp(message.system)))

        for topic in (WORLD_CLOCK, ROOT_CLOCK):
            gazebo.subscribe(
                GazeboClock, topic,
                lambda message, source=topic: on_gazebo_clock(message, source),
            )
        gazebo.subscribe(
            GazeboString, WATCHDOG,
            lambda message: queue.put((monotonic(), "watchdog", message.data)),
        )
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("clock_prearm_trace")
        stack.callback(node.destroy_node)
        inputs = RosPolicyInputs(node, monitor_gazebo_clock=True)
        last_epoch = 0
        node.create_subscription(
            RosClock, "/clock",
            lambda message: queue.put(
                (monotonic(), "ros:/clock", stamp(message.clock))
            ), qos_profile_sensor_data,
        )
        assert not node.get_publishers_info_by_topic("/cmd_vel"), (
            "no-motion trace requires no final command publisher"
        )
        launch_args = (
            "timeout", "-k", "6s", "-s", "INT", "35s", "ros2", "launch",
            "robot_aplus_simulation", "simulation.launch.py", "gui:=false",
            "world:=motion_safety_fixture", "isolated_scan_bridge:=true",
        )
        started = monotonic()
        events.append(("trace_start", started, None))
        first = process(stack, output / "launch_first.log", *launch_args)
        events.append(("launch_first", monotonic(), first.pid))
        second = None
        duplicate_stopped = False
        reset_requested = False
        reset_response_logged = False
        reset_future = None
        model_before = None
        model_after = None
        model_before_future = None
        model_after_future = None
        deadline = monotonic() + (30 if reset else 22 if duplicate else 16)
        duplicate_due = monotonic() + 6
        last_ros_sim = None
        next_topology = 0.0
        while monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.01)
            while not queue.empty():
                item = queue.get()
                samples.append(item)
                if item[1] == "ros:/clock":
                    last_ros_sim = item[2]
            now = monotonic()
            if reset and model_before_future is None and now >= duplicate_due - 1:
                model_before_future = requests.submit(
                    subprocess.run, ("gz", "model", "--list"),
                    capture_output=True, text=True, timeout=5, check=False,
                )
            if model_before_future is not None and model_before_future.done() and model_before is None:
                result = model_before_future.result()
                model_before = {"returncode": result.returncode, "stdout": result.stdout,
                                "stderr": result.stderr, "wall": now}
            if duplicate and second is None and now >= duplicate_due:
                second = process(stack, output / "launch_second.log", *launch_args)
                events.append(("launch_second", now, second.pid))
            if duplicate and second is not None and not duplicate_stopped and now >= duplicate_due + 5:
                stop(second)
                duplicate_stopped = True
                events.append(("launch_second_stopped", monotonic(), second.pid))
            if (reset and not reset_requested and now >= duplicate_due
                    and last_ros_sim is not None and last_ros_sim >= 1.0):
                reset_requested = True
                request = WorldControl()
                if reset_time_only:
                    request.reset.time_only = True
                else:
                    request.reset.all = True
                events.append(("reset_requested", now, "time_only" if reset_time_only else "all"))
                reset_future = requests.submit(
                    gazebo.request, "/world/aplus/control", request,
                    WorldControl, GazeboBoolean, 3000
                )
            if reset_future is not None and reset_future.done() and not reset_response_logged:
                reset_response_logged = True
                ok, response = reset_future.result()
                events.append(("reset_acknowledged", monotonic(), ok and response.data))
            if reset and last_epoch > 0 and model_after_future is None:
                model_after_future = requests.submit(
                    subprocess.run, ("gz", "model", "--list"),
                    capture_output=True, text=True, timeout=5, check=False,
                )
            if model_after_future is not None and model_after_future.done() and model_after is None:
                result = model_after_future.result()
                model_after = {"returncode": result.returncode, "stdout": result.stdout,
                               "stderr": result.stderr, "wall": now}
            if now >= next_topology:
                feedback = inputs.snapshot()
                if feedback.clock_epoch != last_epoch:
                    events.append(("clock_epoch", now, feedback.clock_epoch))
                    last_epoch = feedback.clock_epoch
                publishers = [
                    {"node": info.node_name, "namespace": info.node_namespace,
                     "gid": bytes(info.endpoint_gid).hex()}
                    for info in node.get_publishers_info_by_topic("/clock")
                ]
                final_publishers = [
                    info.node_name for info in node.get_publishers_info_by_topic("/cmd_vel")
                ]
                topology.append({
                    "wall": now, "clock_publishers": publishers,
                    "gz_process": gazebo_process_identity(output / "launch_first.log"),
                    "gz_clock_sources": [str(source) for source in gazebo.topic_info(WORLD_CLOCK)[0]],
                    "cmd_vel_publishers": final_publishers,
                    "gz_world_clock_publishers": len(gazebo.topic_info(WORLD_CLOCK)[0]),
                    "gz_root_clock_publishers": len(gazebo.topic_info(ROOT_CLOCK)[0]),
                    "gz_watchdog_publishers": len(gazebo.topic_info(WATCHDOG)[0]),
                    "gz_guarded_publishers": len(gazebo.topic_info("/model/robot_aplus/guarded_cmd_vel")[0]),
                    "gz_lidar_publishers": len(gazebo.topic_info("/lidar")[0]),
                    "gz_odom_publishers": len(gazebo.topic_info("/model/robot_aplus/odometry")[0]),
                    "ros_scan_publishers": node.count_publishers("/scan"),
                    "ros_odom_publishers": node.count_publishers("/odom"),
                    "clock_epoch": feedback.clock_epoch,
                    "clock_recovery_pending": feedback.has_clock_rewound,
                    "clock_source_count": feedback.clock_publisher_count,
                })
                assert not final_publishers, "unexpected command owner"
                next_topology = now + 0.5
            if first.poll() is not None:
                events.append(("launch_first_exited", now, first.returncode))
                break
        events.append(("trace_end", monotonic(), None))
        inputs.close()
        gazebo.unsubscribe(WORLD_CLOCK)
        gazebo.unsubscribe(ROOT_CLOCK)
        gazebo.unsubscribe(WATCHDOG)
        while not queue.empty():
            samples.append(queue.get())
    with (output / "gazebo_clock_fields.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("receipt_monotonic_wall", "topic", "sim_seconds",
                         "real_seconds", "system_seconds"))
        while not details_queue.empty():
            writer.writerow(details_queue.get())
    with (output / "clock_messages.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("receipt_monotonic_wall", "source", "sim_seconds_or_status"))
        writer.writerows(samples)
    (output / "events.json").write_text(json.dumps(events, indent=2))
    (output / "topology.json").write_text(json.dumps(topology, indent=2))
    if reset:
        (output / "model_lifecycle.json").write_text(json.dumps(
            {"before": model_before, "after": model_after}, indent=2
        ))
    previous = {}
    backward = []
    for wall, source, value in samples:
        if source == "watchdog":
            continue
        if not math.isfinite(value) or value < 0:
            backward.append((wall, source, "invalid", value))
        elif source in previous and value < previous[source]:
            backward.append((wall, source, previous[source], value))
        previous[source] = value
    summary = {
        "duplicate_launch": duplicate,
        "intentional_reset": reset,
        "reset_mode": "time_only" if reset_time_only else "all" if reset else None,
        "clock_samples": {
            source: sum(item[1] == source for item in samples)
            for source in sorted({row[1] for row in samples})
        },
        "backward_or_invalid": backward[:50],
        "clock_publishers_max": max(
            (len(entry["clock_publishers"]) for entry in topology), default=0
        ),
        "gazebo_world_clock_publishers_max": max(
            (entry["gz_world_clock_publishers"] for entry in topology), default=0
        ),
        "clock_epoch_max": max(
            (entry["clock_epoch"] for entry in topology), default=0
        ),
        "nonzero_command_owner": any(
            entry["cmd_vel_publishers"] for entry in topology
        ),
        "watchdog_status_count": sum(row[1] == "watchdog" for row in samples),
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary), flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--duplicate", action="store_true")
    parser.add_argument("--reset", action="store_true")
    parser.add_argument("--reset-time-only", action="store_true")
    args = parser.parse_args()
    if args.duplicate and (args.reset or args.reset_time_only):
        parser.error("choose one clock fault per trace")
    run(args.output, args.duplicate, args.reset or args.reset_time_only,
        args.reset_time_only)


if __name__ == "__main__":
    main()
