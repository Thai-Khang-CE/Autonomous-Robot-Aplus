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
import select
import subprocess
import shutil
import sys
from threading import Event, Timer
from time import monotonic, monotonic_ns

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from gz.msgs10.boolean_pb2 import Boolean as GazeboBoolean
from gz.msgs10.stringmsg_pb2 import StringMsg as GazeboString
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robot_aplus_rl.command_owner_identity import (
    is_authorized_endpoint, is_current_process, process_identity, publisher_gid,
)
from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.independent_abort import write_json_atomic
from robot_aplus_rl.scan_observation import (
    LaserScan as OfflineScan, PlanarGoal, PlanarPose, ScanPreprocessor,
)
from qualify_gazebo_stop import (
    ANGULAR_STOP_ROTATION, ANGULAR_STOP_SPEED, ARM, DWELL, ODOM,
    STOP_DISTANCE, STOP_SPEED, STOP_TIME, candidate, ground_truth, pose_sample, save_rows,
)
from verify_gazebo_command_path import (
    ESTOP, GUARDED, STATUS, TOPIC, _group_members, command, process, service,
)

GOAL_X = 0.8
LINEAR_CAP = 0.02
ANGULAR_CAP = 0.04
STOP_EVENT = "/model/robot_aplus/command_watchdog/stop_event"
POLICY_ACTIVE_WINDOW = 0.80
POLICY_STOP_TARGET_WINDOW = 0.78
INDEPENDENT_ABORT_WINDOW = 0.90
FAULT_INJECTION_DEADLINE = 0.55
FAULT_REASONS = {"timeout": "stale_command", "sensor_loss": "stale_feedback"}
PHASES = ("preflight", "moving_stop", "policy_readiness", "timeout", "sensor_loss",
          "emergency_stop", "bounded_navigation")
MAX_GAZEBO_CLOCK_AGE_S = 0.3
SUPERVISOR_DDS_PROFILE = "supervisor_fastdds_loopback.xml"
COMMAND_BRIDGE_NAME = "qualification_command_bridge"
FIXTURE_SHUTDOWN = "/robot_aplus/qualification/shutdown"


def parse_gazebo_clock_lines(lines, now, recorder_running, max_age_s=MAX_GAZEBO_CLOCK_AGE_S):
    """Return the newest complete, current-domain, fresh clock recorder row."""
    if not recorder_running:
        raise RuntimeError("Gazebo clock recorder unavailable")
    for line in reversed(lines[1:]):
        fields = line.split(",")
        if len(fields) != 3:
            continue
        try:
            wall, sim_time, epoch = float(fields[0]), float(fields[1]), int(fields[2])
        except ValueError:
            continue
        age = now - wall
        if (not math.isfinite(wall) or not math.isfinite(sim_time) or epoch < 0
                or age < 0 or age > max_age_s):
            continue
        return {"receipt_wall": wall, "sim_time": sim_time, "epoch": epoch}
    raise RuntimeError("no complete fresh Gazebo clock sample")


def load_trace_rows(path):
    contents = path.read_text(encoding="utf-8")
    if contents and not contents.endswith("\n"):
        contents = contents.rsplit("\n", 1)[0] if "\n" in contents else ""
    return [json.loads(line) for line in contents.splitlines()]


def verify_stop_output(publications, accepted, trigger_wall, detected_wall, zero_published_wall):
    """Check writer and reader boundaries independently for unstamped Twist."""
    detected_ns = round(detected_wall * 1e9)
    zero_published_ns = round(zero_published_wall * 1e9)
    timelined = [row for row in publications if row["event"] == "cmd_vel_publish_return"]
    after_detection = [row for row in timelined if row["publish_started_ns"] >= detected_ns]
    assert all(row["linear_x"] == row["angular_z"] == 0 for row in after_detection), (
        "supervisor published nonzero after detecting the stop"
    )
    zero_return = next((row for row in after_detection
                        if row["publish_finished_ns"] <= zero_published_ns), None)
    assert zero_return is not None, "correlated zero publication missing from source trace"
    zero_received = next((wall for wall, v, w in accepted
                          if wall >= zero_return["publish_started_ns"] / 1e9 and v == w == 0),
                         None)
    assert zero_received is not None and zero_received - trigger_wall <= STOP_TIME, (
        "no timely zero command observed in the ROS reader"
    )
    assert all(v == w == 0 for wall, v, w in accepted if wall >= zero_received), (
        "observer received nonzero after its first stop zero"
    )
    return zero_received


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
        Path(get_package_prefix("ros_gz_bridge")) / "lib/ros_gz_bridge/parameter_bridge",
        share.parents[1] / "lib/libcommand_watchdog.so",
        share.parents[1] / "lib/libfixture_shutdown.so",
        share / "worlds/motion_safety_fixture.sdf",
        share / "urdf/simulation.urdf.xacro",
        share / "config/bridge.yaml",
        share / "config/bridge_policy_command.yaml",
        share / "config/bridge_policy_feedback.yaml",
        share / "config" / SUPERVISOR_DDS_PROFILE,
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve(),
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().parents[1] / "src/robot_aplus_rl/ros_policy_worker.py",
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().parents[1] / "src/robot_aplus_rl/ros_policy_inputs.py",
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().parents[1] / "src/robot_aplus_rl/ros_command_supervisor.py",
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().parents[1] / "src/robot_aplus_rl/diagnostic_ptrace.py",
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().parents[1] / "src/robot_aplus_rl/ros_shutdown.py",
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().parents[1] / "src/robot_aplus_rl/policy_trace.py",
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().parents[1] / "src/robot_aplus_rl/gz_clock_topology_monitor.py",
        share / "launch/simulation.launch.py",
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().with_name("record_gazebo_clock.py"),
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().with_name("independent_gazebo_abort.py"),
        Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().parents[1] / "src/robot_aplus_rl/independent_abort.py",
    )
    return {path.name: sha256(path.read_bytes()).hexdigest() for path in paths}


def supervisor_command(
    profile, *, safety_goal_topic=None, safety_goal_tolerance_m=None,
    laser_inf_is_no_return=False,
):
    if os.environ.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp") != "rmw_fastrtps_cpp":
        raise RuntimeError("policy qualification requires rmw_fastrtps_cpp")
    if not profile.is_file():
        raise RuntimeError("missing simulation supervisor DDS loopback profile")
    # LOCALHOST in Jazzy adds SHM as a user transport, overriding the builtin
    # transport selector. The profile replaces that setup with explicit loopback
    # initial peers and UDPv4 alone, scoped to this simulation supervisor.
    command = [
        "/usr/bin/env", "-u", "FASTDDS_DEFAULT_PROFILES_FILE",
        "-u", "FASTDDS_ENVIRONMENT_FILE", "-u", "SKIP_DEFAULT_XML",
        "RMW_IMPLEMENTATION=rmw_fastrtps_cpp",
        "ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT",
        f"FASTRTPS_DEFAULT_PROFILES_FILE={profile}",
        sys.executable, "-m", "robot_aplus_rl.ros_command_supervisor",
    ]
    parameters = []
    if safety_goal_topic is not None:
        if not safety_goal_topic.startswith("/"):
            raise ValueError("safety goal topic must be absolute")
        parameters.extend(["-p", f"safety_goal_topic:={safety_goal_topic}"])
    if safety_goal_tolerance_m is not None:
        if safety_goal_topic != "/policy_safety/goal_pose":
            raise ValueError("pilot goal tolerance requires the independent Nav2 safety goal")
        parameters.extend(["-p", f"safety_goal_tolerance_m:={safety_goal_tolerance_m}"])
    if laser_inf_is_no_return:
        parameters.extend(["-p", "laser_inf_is_no_return:=true"])
    if parameters:
        command.extend(["--ros-args", *parameters])
    return tuple(command)


def verify_loopback_transport(pid, profile, evidence_path):
    proc = Path(f"/proc/{pid}")
    env = (proc / "environ").read_bytes().split(b"\0")
    maps = (proc / "maps").read_text().splitlines()
    dds_shm = [line for line in maps if "/dev/shm/" in line and any(
        marker in line for marker in ("fastrtps_", "fastdds_")
    )]
    socket_inodes = set()
    for fd in (proc / "fd").iterdir():
        try:
            name = fd.readlink().name
        except FileNotFoundError:
            continue
        if name.startswith("socket:[") and name.endswith("]"):
            socket_inodes.add(name[8:-1])
    udp_rows = [row.split() for row in (proc / "net/udp").read_text().splitlines()[1:]]
    udp_local = [row[1] for row in udp_rows if row[9] in socket_inodes]
    # The Gazebo clock topology monitor owns the two standard Gazebo
    # Transport discovery sockets, ports 10317 and 10318.
    dds_udp = [endpoint for endpoint in udp_local
               if endpoint not in {"00000000:284D", "00000000:284E"}]
    profile_used = f"FASTRTPS_DEFAULT_PROFILES_FILE={profile}".encode() in env
    evidence_path.write_text(json.dumps({
        "pid": pid,
        "profile": str(profile),
        "profile_sha256": sha256(profile.read_bytes()).hexdigest(),
        "process_profile_matches": profile_used,
        "udp_ipv4_local_endpoints": udp_local,
        "dds_udp_ipv4_local_endpoints": dds_udp,
        "dds_shm_mappings": dds_shm,
    }, indent=2))
    if (not profile_used or dds_shm or not dds_udp
            or not all(endpoint.startswith("0100007F:") for endpoint in dds_udp)):
        raise RuntimeError(f"process {pid} did not establish Fast DDS over loopback UDPv4")


def process_identity_snapshot(pid):
    proc = Path("/proc") / str(pid)
    stat = proc.joinpath("stat").read_text().rsplit(")", 1)[1].split()
    status = {}
    for line in proc.joinpath("status").read_text().splitlines():
        key, _, value = line.partition(":")
        if key in ("NSpid", "NStgid"):
            status[key.lower()] = value.strip()
    try:
        argv = [item.decode("utf-8", "replace") for item in
                proc.joinpath("cmdline").read_bytes().rstrip(b"\0").split(b"\0")]
    except OSError:
        argv = []
    try:
        executable = str(proc.joinpath("exe").resolve())
    except OSError:
        executable = None
    return {
        "pid": pid, "state": stat[0], "ppid": int(stat[1]),
        "pgid": int(stat[2]), "sid": int(stat[3]), "start_ticks": stat[19],
        "comm": proc.joinpath("comm").read_text().strip(),
        "exe": executable, "argv": argv, **status,
    }


def capture_loaded_watchdog(directory, lifecycle_path, expected_sha256):
    rows = []
    for line in lifecycle_path.read_text().splitlines():
        rows.append(json.loads(line))
    ready, = [row for row in rows if row.get("event") == "diagnostic_ready"]
    assert ready.get("version") == "shutdown_diag_v1"
    assert ready.get("configured") is True
    assert ready.get("boot_id") == Path(
        "/proc/sys/kernel/random/boot_id"
    ).read_text().strip()
    pid = ready["pid"]
    identity = process_identity_snapshot(pid)
    maps = Path("/proc") / str(pid) / "maps"
    mapped = []
    for line in maps.read_text().splitlines():
        fields = line.split(maxsplit=5)
        if len(fields) == 6 and fields[5].endswith("libcommand_watchdog.so"):
            mapped.append({"line": line, "path": fields[5]})
    paths = sorted({item["path"] for item in mapped})
    assert len(paths) == 1, f"expected one loaded watchdog binary path, got {paths}"
    binary_path = Path(paths[0])
    digest = sha256(binary_path.read_bytes()).hexdigest()
    assert digest == expected_sha256, "loaded watchdog binary differs from fixture fingerprint"
    result = {
        "diagnostic_version": "shutdown_diag_v1",
        "ready_event": ready,
        "process_identity": identity,
        "mapped_library_path": str(binary_path),
        "mapped_library_sha256": digest,
        "matching_maps_lines": mapped,
        "expected_library_sha256": expected_sha256,
    }
    (directory / "loaded_plugin_identity.json").write_text(json.dumps(result, indent=2))
    return result


def stop_fixture_server(launch, identity):
    """Stop the verified fixture server through Transport before launch signals its children."""
    pid = identity["pid"]
    fd = os.pidfd_open(pid)
    try:
        current = process_identity_snapshot(pid)
        if (current["start_ticks"] != identity["start_ticks"]
                or current["pgid"] != launch.pid or current["sid"] != launch.pid):
            raise RuntimeError("fixture server identity changed before shutdown")
        result = subprocess.run([
            "gz", "service", "-s", FIXTURE_SHUTDOWN, "--reqtype", "gz.msgs.Boolean",
            "--reptype", "gz.msgs.Boolean", "--timeout", "1000", "--req", "data: true",
        ], text=True, capture_output=True, timeout=2.0, check=True)
        if result.stdout.strip() != "data: true":
            raise RuntimeError(f"server stop not acknowledged: {result.stdout!r}")
        poll = select.poll()
        poll.register(fd, select.POLLIN)
        if not poll.poll(1500):
            raise RuntimeError("Gazebo acknowledged stop but did not exit")
    finally:
        os.close(fd)


def verify_stopping(truth, odometry, fault, *, require_pre_fault_motion=True):
    before = [row for row in odometry if fault - 0.15 <= row[1] <= fault]
    if require_pre_fault_motion:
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
    pulse_only = args.phase == "moving_stop"
    fault_trial = args.phase in FAULT_REASONS
    scheduled_stop = pulse_only or args.phase == "bounded_navigation"
    bounded = scheduled_stop or fault_trial
    if args.phase != "preflight":
        if args.preflight is None or json.loads(args.preflight.read_text()) != fixture_fingerprint():
            raise RuntimeError("matching no-motion preflight is required")
    if pulse_only:
        (directory / "run_config.json").write_text(json.dumps({
            "phase": args.phase, "world": "motion_safety_fixture",
            "pulse_linear_cap_mps": LINEAR_CAP, "pulse_angular_cap_radps": ANGULAR_CAP,
            "motion_window_limit_s": POLICY_ACTIVE_WINDOW,
            "abort_target_s": INDEPENDENT_ABORT_WINDOW,
            "stop_time_wall_s": STOP_TIME, "stop_distance_m": STOP_DISTANCE,
            "stop_rotation_rad": ANGULAR_STOP_ROTATION,
            "fixture_fingerprint": fixture_fingerprint(),
        }, indent=2))
    elif args.phase != "preflight":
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
    endpoint_samples = []
    clocks = []
    clock_state = {"ros_previous": None, "epoch": 0}
    os.environ["ROBOT_APLUS_GZ_TRACE_PATH"] = str(directory / "watchdog.jsonl")
    os.environ["ROBOT_APLUS_LIFECYCLE_TRACE_PATH"] = str(
        directory / "watchdog_lifecycle_markers.jsonl"
    )
    os.environ["ROBOT_APLUS_TRACE_PATH"] = str(directory / "supervisor.jsonl")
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
                         "isolated_scan_bridge:=true", "isolated_command_bridge:=true",
                         shutdown_command=(shutil.which("ros2"), "launch"))
        recorder = process(
            stack, directory / "gazebo_clock.csv", sys.executable,
            str(Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').resolve().with_name("record_gazebo_clock.py")),
        )
        process(stack, status_log, "gz", "topic", "-e", "-t", STATUS)
        process(stack, directory / "odometry_bridge.log", "ros2", "run", "ros_gz_bridge",
                "parameter_bridge", f"{ODOM}@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                "--ros-args", "-r", f"{ODOM}:=/qualification/odometry")
        requests = stack.enter_context(ThreadPoolExecutor(max_workers=1))
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("policy_navigation_probe")
        stack.callback(node.destroy_node)

        def endpoint_snapshot():
            def endpoints(topic):
                return [
                    {"node": item.node_name, "namespace": item.node_namespace,
                     "type": item.topic_type, "gid": bytes(item.endpoint_gid).hex(),
                     "qos": {"reliability": str(item.qos_profile.reliability),
                             "durability": str(item.qos_profile.durability),
                             "history": str(item.qos_profile.history),
                             "depth": item.qos_profile.depth}}
                    for item in node.get_publishers_info_by_topic(topic)
                ]
            return {
                "wall_monotonic": monotonic(),
                "supervisor_pid": supervisor.pid if supervisor is not None else None,
                "supervisor_exit": supervisor.poll() if supervisor is not None else None,
                "ros_cmd_vel": endpoints("/cmd_vel"),
                "ros_cmd_vel_policy": endpoints("/cmd_vel_policy"),
                "ros_clock": endpoints("/clock"),
                "ros_scan": endpoints("/scan"),
                "ros_odom": endpoints("/odom"),
                "ros_watchdog": endpoints("/model/robot_aplus/command_watchdog/status"),
            }

        def save_preflight_trace():
            endpoint_samples.append(endpoint_snapshot())
            (directory / "endpoint_samples.json").write_text(json.dumps(endpoint_samples, indent=2))
            save_rows(directory / "preflight_final_commands.csv",
                      ("receipt_wall", "vx", "yaw_rate"), accepted)
            save_rows(directory / "preflight_clock.csv",
                      ("receipt_wall", "source", "sim_time", "epoch"), clocks)

        stack.callback(save_preflight_trace)
        def on_ros_clock(message):
            sim = message.clock.sec + message.clock.nanosec / 1e9
            previous = clock_state["ros_previous"]
            if previous is not None and sim < previous:
                clock_state["epoch"] += 1
            clock_state["ros_previous"] = sim
            clocks.append((monotonic(), "ros", sim, clock_state["epoch"]))

        node.create_subscription(RosClock, "/clock", on_ros_clock, qos_profile_sensor_data)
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
        next_endpoint = 0.0
        supervisor = None

        def gazebo_clock_snapshot():
            lines = (directory / "gazebo_clock.csv").read_text().splitlines()
            return parse_gazebo_clock_lines(lines, monotonic(), recorder.poll() is None)

        def wait(predicate, seconds):
            nonlocal next_goal, next_endpoint
            deadline = monotonic() + seconds
            while monotonic() < deadline:
                if launch.poll() is not None:
                    raise RuntimeError("Gazebo launch exited")
                now = monotonic()
                if now >= next_goal:
                    goals.publish(goal)
                    next_goal = now + 0.1
                rclpy.spin_once(node, timeout_sec=0.01)
                if now >= next_endpoint:
                    endpoint_samples.append(endpoint_snapshot())
                    next_endpoint = now + 0.25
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
        lifecycle_path = directory / "watchdog_lifecycle_markers.jsonl"
        def diagnostic_plugin_ready():
            if not lifecycle_path.exists():
                return False
            try:
                return any(json.loads(line).get("event") == "diagnostic_ready"
                           for line in lifecycle_path.read_text().splitlines())
            except (OSError, ValueError):
                return False
        wait(diagnostic_plugin_ready, 5)
        fingerprint = fixture_fingerprint()
        plugin_identity = capture_loaded_watchdog(
            directory, lifecycle_path, fingerprint["libcommand_watchdog.so"]
        )
        (directory / "shutdown_diagnostic_manifest.json").write_text(json.dumps({
            "diagnostic_version": "shutdown_diag_v1",
            "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
            "clock": "CLOCK_MONOTONIC",
            "collector_identity": process_identity_snapshot(os.getpid()),
            "launch_wrapper_identity": process_identity_snapshot(launch.pid),
            "launch_process_group_at_plugin_ready": _group_members(launch.pid),
            "loaded_plugin_identity": plugin_identity,
            "harness_shutdown_grace_s": 7,
            "harness_grace_origin": "after verified SIGINT-send attempt",
            "ros_launch_sigterm_timeout_default_s": 5,
            "ros_launch_sigkill_timeout_default_s": 5,
            "ros_launch_timeout_overrides": [],
        }, indent=2))
        assert abs(odometry[-1][2]) < 0.005 and abs(odometry[-1][3]) < 0.005
        assert abs(odometry[-1][5]) < 0.005
        assert not node.get_publishers_info_by_topic("/cmd_vel")
        if args.verify_zero_arm:
            # Reserve the sole candidate endpoint. This probe never publishes a candidate.
            zero_source = node.create_publisher(TwistStamped, "/cmd_vel_policy", 1)
            arm_probe = node.create_client(Trigger, "/policy_safety/arm")
        identity_file = directory.resolve() / "supervisor_identity.json"
        assert not identity_file.exists(), "identity evidence must be fresh"
        os.environ["ROBOT_APLUS_OWNER_IDENTITY"] = str(identity_file)
        dds_profile = (Path(get_package_share_directory("robot_aplus_simulation")) /
                       "config" / SUPERVISOR_DDS_PROFILE)
        supervisor = process(stack, directory / "supervisor.log",
                             *supervisor_command(dds_profile))
        wait(lambda: bool(accepted) and any(
            row[4] == "zero_only" for row in ground_truth(status_log)
        ), 12)
        expected_process = process_identity(supervisor.pid)
        identity_stable_at = None
        def verify_owner():
            nonlocal identity_stable_at
            assert supervisor.poll() is None, "supervisor exited during identity check"
            assert is_current_process(supervisor.pid, expected_process), "supervisor lifecycle changed"
            snapshot = endpoint_snapshot()
            endpoint_samples.append(snapshot)
            endpoints = snapshot["ros_cmd_vel"]
            assert len(endpoints) <= 1, "multiple final publishers"
            if not identity_file.exists():
                return False
            try:
                identity = json.loads(identity_file.read_text())
            except ValueError:
                return False
            assert all(identity[k] == v for k, v in expected_process.items()), "stale identity file"
            if endpoints:
                assert endpoints[0]["gid"] == identity["gid"], "unauthorized final endpoint"
                assert endpoints[0]["node"] in ("_NODE_NAME_UNKNOWN_", "command_safety_supervisor"), (
                    "unauthorized final node"
                )
            authorized = is_authorized_endpoint(endpoints, identity["gid"])
            if not authorized:
                identity_stable_at = None
                return False
            if identity_stable_at is None:
                identity_stable_at = monotonic()
            return monotonic() - identity_stable_at >= 0.1

        wait(verify_owner, 3)
        verify_loopback_transport(supervisor.pid, dds_profile,
                                  directory / "supervisor_transport.json")
        bridge_executable = (Path(get_package_prefix("ros_gz_bridge")) /
                             "lib/ros_gz_bridge/parameter_bridge").resolve()
        bridge_process, = [member for member in _group_members(launch.pid)
                           if member["exe"] == str(bridge_executable)
                           and f"__node:={COMMAND_BRIDGE_NAME}" in member["argv"]]
        command_readers = node.get_subscriptions_info_by_topic("/cmd_vel")
        bridge_reader, = [reader for reader in command_readers
                          if reader.node_name == COMMAND_BRIDGE_NAME
                          and reader.node_namespace == "/"
                          and reader.topic_type == "geometry_msgs/msg/Twist"]
        verify_loopback_transport(bridge_process["pid"], dds_profile,
                                  directory / "command_bridge_transport.json")
        (directory / "command_bridge_identity.json").write_text(json.dumps({
            "process": bridge_process, "subscription_gid": bytes(bridge_reader.endpoint_gid).hex(),
            "topic": "/cmd_vel", "profile": str(dds_profile)
        }, indent=2))
        owner_at_gate = endpoint_snapshot()
        (directory / "owner_at_gate.json").write_text(json.dumps(owner_at_gate, indent=2))
        assert len(node.get_publishers_info_by_topic("/scan")) == 1
        for topic in (TOPIC, GUARDED):
            listing = command("gz", "topic", "-i", "-t", topic)
            slug = "watchdog_input" if topic == TOPIC else "guarded_controller"
            (directory / f"gazebo_{slug}_before_stop.txt").write_text(listing)
            assert len(re.findall(r"tcp://", listing.split("Subscribers", 1)[0])) == 1
        abort_probe_started = monotonic()
        ok, response = gazebo.request(
            ESTOP, GazeboBoolean(data=False), GazeboBoolean, GazeboBoolean, 1500
        )
        (directory / "abort_probe.json").write_text(json.dumps({
            "wall_start": abort_probe_started, "wall_end": monotonic(),
            "transport_ok": ok, "response_latched": bool(response.data),
            "supervisor_exit": supervisor.poll(),
            "owner": endpoint_snapshot(),
        }, indent=2))
        assert ok and not response.data, "downstream abort service not ready or already latched"
        if args.inspect_abort_latency:
            # Diagnostic false requests cannot latch, arm or publish a command.
            # Keep the observer executor running while the isolated clients execute.
            for transport in ("cli", "native"):
                client = process(
                    stack, directory / f"stop_probe_{transport}.log", sys.executable,
                    str(Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').with_name("inspect_gazebo_stop_latency.py")),
                    "--transport", transport,
                    "--log", str(directory / f"stop_probe_{transport}.jsonl"),
                )
                wait(lambda: client.poll() is not None, 4)
                assert client.returncode == 0, f"{transport} read-only stop probe failed"
                assert all(v == w == 0 for _, v, w in accepted)
                assert verify_owner(), "command owner changed during read-only probe"

        def prepare_scheduled_abort():
            trace = directory / "external_abort.jsonl"
            ready = directory / "external_abort_ready.json"
            schedule = directory / "external_abort_schedule.json"
            child = process(
                stack, directory / "external_abort.log", sys.executable,
                str(Path('/home/nvviet05/robot_aplus_ws/repo/ai/scripts/verify_policy_navigation.py').with_name("independent_gazebo_abort.py")),
                "--schedule", str(schedule), "--ready", str(ready), "--log", str(trace),
            )
            def prepared():
                assert child.poll() is None, "independent abort client exited before ready"
                return ready.exists()
            wait(prepared, 3)
            record = json.loads(ready.read_text())
            assert record["pid"] == child.pid and record["boot_id"] == expected_process["boot"]
            assert record["clock"] == "CLOCK_MONOTONIC" and record["warmup_success"]
            assert 0 <= monotonic_ns() - record["monotonic_ns"] <= 300_000_000
            return child, schedule, trace

        def wait_for_independent_abort(child, trace, epoch):
            def latched_with_dwell():
                assert child.poll() in (None, 0), "independent abort request failed"
                assert gazebo_clock_snapshot()["epoch"] == epoch
                truth = ground_truth(status_log)
                latched = [row for row in truth if row[4] == "emergency_stop"]
                if not latched:
                    return False
                after = [row for row in odometry if row[1] >= latched[0][1]]
                assert all(row[5] for row in latched), "nonzero targets after independent E-stop"
                assert all(abs(row[4]) <= STOP_SPEED and abs(row[6]) <= ANGULAR_STOP_SPEED
                           for row in after), "motion after independent E-stop"
                return (child.poll() == 0 and len(latched) >= 4 and len(after) >= 4
                        and latched[-1][0] - latched[0][0] >= DWELL
                        and after[-1][0] - after[0][0] >= DWELL)
            try:
                wait(latched_with_dwell, 3)
            finally:
                # Persist a failure snapshot too; never evaluate an empty latch as min().
                truth = ground_truth(status_log)
                save_rows(directory / "independent_abort_pose.csv",
                          ("sim", "wall", "x", "y", "state", "wheel_targets_zero", "yaw"), truth)
                save_rows(directory / "independent_abort_odometry.csv",
                          ("sim", "wall", "x", "y", "vx", "yaw", "yaw_rate"), odometry)
            result, = [r for r in load_trace_rows(trace) if r["event"] == "stop_request_return"]
            assert result["success"] and result["boot_id"] == expected_process["boot"]
            fallback = min(row[1] for row in truth if row[4] == "emergency_stop")
            # Observation may take longer for simulation dwell, but latch latency may not.
            assert 0 <= fallback - result["deadline_ns"] / 1e9 <= STOP_TIME, "late independent abort"
            assert result["requested_ns"] <= result["completed_ns"]
            return fallback
        def stop_zero_session(epoch):
            event_id = f"{args.phase}-{os.getpid()}"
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
            before_stop = [row for row in ground_truth(status_log)
                           if row[1] < trigger]
            unsafe_states = {"expired", "simulator_stalled", "invalid_command",
                             "paused", "qualification_boundary"}
            assert not any(row[4] in unsafe_states for row in before_stop), (
                "watchdog latched before correlated preflight stop"
            )
            assert gazebo_clock_snapshot()["epoch"] == epoch
            for topic in (TOPIC, GUARDED):
                listing = command("gz", "topic", "-i", "-t", topic)
                slug = "watchdog_input" if topic == TOPIC else "guarded_controller"
                (directory / f"gazebo_{slug}_after_stop.txt").write_text(listing)
                assert len(re.findall(r"tcp://", listing.split("Subscribers", 1)[0])) == 1
            (directory / "preflight_stop_event.json").write_text(json.dumps({
                "event_id": event_id, "trigger_monotonic_wall": trigger,
                "downstream_received_wall": float(received.group(1)),
                "acknowledged_monotonic_wall": acknowledged,
            }, indent=2))
            if len(gazebo.service_info(FIXTURE_SHUTDOWN)) != 1:
                raise RuntimeError("expected one isolated Gazebo server stop service")
            launch._stop_fixture_server = lambda: stop_fixture_server(
                launch, plugin_identity["process_identity"]
            )

        if args.phase == "preflight":
            clock_before_stop = gazebo_clock_snapshot()
            (directory / "clock_before_stop.json").write_text(
                json.dumps(clock_before_stop, indent=2)
            )
            assert clock_before_stop["epoch"] == clock_state["epoch"], (
                "ROS and Gazebo clock epochs disagree"
            )
            if args.verify_zero_arm:
                wait(lambda: arm_probe.service_is_ready()
                     and zero_source.get_subscription_count() >= 1, 3)
                assert verify_owner(), "owner authorization changed before arm"
                requested = monotonic()
                reply = arm_probe.call_async(Trigger.Request())
                wait(reply.done, 2)
                result = reply.result()
                (directory / "explicit_arm.json").write_text(json.dumps({
                    "requested_wall": requested, "reply_wall": monotonic(),
                    "accepted": result.success, "reason": result.message,
                    "epoch": clock_state["epoch"],
                }, indent=2))
                assert result.success, result.message
                wait(lambda: any(t > requested for t, _, _ in accepted), 1)
                if args.zero_arm_observation_seconds:
                    observation_start = monotonic()
                    observation_end = observation_start + args.zero_arm_observation_seconds
                    def observed_zero_window():
                        assert verify_owner(), "owner changed during zero-only observation"
                        assert gazebo_clock_snapshot()["epoch"] == clock_before_stop["epoch"]
                        truth = ground_truth(status_log)
                        assert not any(
                            row[4] in {"expired", "simulator_stalled", "invalid_command",
                                       "paused", "qualification_boundary"}
                            for row in truth if row[1] >= requested
                        ), "downstream fault during zero-only observation"
                        assert all(v == 0 and w == 0 for _, v, w in accepted)
                        return monotonic() >= observation_end
                    wait(observed_zero_window, args.zero_arm_observation_seconds + 1)
                    (directory / "zero_observation.json").write_text(json.dumps({
                        "start_wall": observation_start, "end_wall": monotonic(),
                        "required_s": args.zero_arm_observation_seconds,
                    }, indent=2))
            if args.verify_scheduled_abort:
                abort, schedule, trace = prepare_scheduled_abort()
                deadline_ns = monotonic_ns() + round(INDEPENDENT_ABORT_WINDOW * 1e9)
                write_json_atomic(schedule, {
                    "clock": "CLOCK_MONOTONIC", "boot_id": expected_process["boot"],
                    "deadline_ns": deadline_ns, "event_id": f"zero-abort-{os.getpid()}",
                })
                latched = wait_for_independent_abort(abort, trace, clock_before_stop["epoch"])
                assert all(v == w == 0 for _, v, w in accepted)
                (directory / "independent_abort_verification.json").write_text(json.dumps({
                    "zero_only": True, "deadline_ns": deadline_ns,
                    "latched_ground_wall": latched,
                    "deadline_to_latched_s": latched - deadline_ns / 1e9,
                    "required_sim_dwell_s": DWELL, "stop_threshold_s": STOP_TIME,
                }, indent=2))
            stop_zero_session(clock_before_stop["epoch"])
            (directory / "approved_policy_fixture.json").write_text(
                json.dumps(fixture_fingerprint(), indent=2)
            )
            print(json.dumps({"phase": "preflight", "pass": True,
                              "scan_count": len(scans[-1][1].ranges)}), flush=True)
            return

        if args.phase == "policy_readiness":
            readiness_epoch = gazebo_clock_snapshot()["epoch"]

        def verify_disarmed_readiness():
            assert verify_owner(), "final command ownership changed with worker starting"
            assert clock_state["epoch"] == readiness_epoch
            assert all(v == 0 and w == 0 for _, v, w in accepted)
            assert not any(row[4] in {"expired", "simulator_stalled", "invalid_command",
                                       "paused", "qualification_boundary"}
                           for row in ground_truth(status_log)), "watchdog fault without arm"

        if pulse_only:
            pulse_source = node.create_publisher(TwistStamped, "/cmd_vel_policy", 1)
            pulse_gid = publisher_gid(pulse_source)

            def pulse_ready():
                endpoints = endpoint_snapshot()["ros_cmd_vel_policy"]
                if endpoints:
                    assert len(endpoints) == 1 and endpoints[0]["gid"] == pulse_gid
                return bool(endpoints) and pulse_source.get_subscription_count() >= 1

            wait(pulse_ready, 3)
        else:
            # Start inference only after a single advancing simulator clock and
            # fresh fixture data exist; a stale simulator is rejected before launch.
            worker_identity_path = (directory / "worker_identity.json").resolve()
            worker_trace_path = (directory / "worker.jsonl").resolve()
            assert not worker_identity_path.exists() and not worker_trace_path.exists()
            worker = process(
                stack, directory / "worker.log", "/usr/bin/env",
                f"ROBOT_APLUS_TRACE_PATH={worker_trace_path}",
                f"ROBOT_APLUS_WORKER_IDENTITY={worker_identity_path}",
                sys.executable, "-m", "robot_aplus_rl.ros_policy_worker", "--algorithm", args.algorithm,
                "--checkpoint", str(args.checkpoint), "--expected-sha256",
                args.expected_sha256, "--ros-args", "-p",
                "qualification_max_linear_mps:=0.02", "-p",
                "qualification_max_angular_radps:=0.04",
            )
            def worker_discovered():
                if worker.poll() is not None:
                    raise RuntimeError(f"policy worker exited with status {worker.returncode}")
                if args.phase == "policy_readiness":
                    verify_disarmed_readiness()
                return (len(candidates) >= 2 and worker_identity_path.exists()
                        and len(node.get_publishers_info_by_topic("/cmd_vel_policy")) == 1)

            wait(worker_discovered, 40)
            worker_identity = json.loads(worker_identity_path.read_text())

            def verify_worker_owner():
                endpoints = endpoint_snapshot()["ros_cmd_vel_policy"]
                return (worker.poll() is None and is_current_process(worker.pid, worker_identity)
                        and len(endpoints) == 1
                        and endpoints[0]["gid"] == worker_identity["gid"]
                        and endpoints[0]["node"] == "policy_worker"
                        and endpoints[0]["type"] == "geometry_msgs/msg/TwistStamped")

            assert verify_worker_owner(), "policy worker endpoint does not match its process"
        if args.phase == "policy_readiness":
            # Keep the default smoke window short, but allow an explicit
            # no-arm readiness observation long enough for DDS/Gazebo topic
            # discovery to settle. This phase returns before creating an arm
            # client or requesting authorization.
            readiness_started = monotonic()
            def observed_worker():
                verify_disarmed_readiness()
                assert verify_worker_owner(), "candidate owner changed"
                return (len(candidates) >= 8
                        and monotonic() - readiness_started >= args.readiness_window_s)

            wait(observed_worker, args.readiness_window_s + 3.0)
            stop_zero_session(readiness_epoch)
            save_rows(directory / "candidates.csv",
                      ("receipt_wall", "created_wall", "vx", "yaw_rate"), candidates)
            print(json.dumps({"phase": args.phase, "algorithm": args.algorithm,
                              "candidate_count": len(candidates),
                              "nonzero_candidates": sum(v > 0 or w != 0
                                                        for _, _, v, w in candidates),
                              "worker_log": str(directory / "worker.log")}), flush=True)
            return
        expected_candidate_node = node.get_name() if pulse_only else "policy_worker"
        assert [x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel_policy")] == [
            expected_candidate_node
        ]
        if pulse_only:
            assert pulse_ready()
        else:
            wait(lambda: any(v > 0 or abs(w) > 0 for _, _, v, w in candidates[-3:])
                 and len(scans) >= 3 and abs(scans[-1][0] - odometry[-1][0]) < 0.25, 8)
        arm = node.create_client(Trigger, "/policy_safety/arm")
        assert arm.wait_for_service(timeout_sec=2)
        assert verify_owner(), "final command ownership changed before arm"
        if not pulse_only:
            assert verify_worker_owner(), "candidate publisher changed before arm"
        assert all(v == 0 and w == 0 for _, v, w in accepted)
        assert not any(row[4] in ("expired", "simulator_stalled", "invalid_command",
                                  "paused", "qualification_boundary")
                       for row in ground_truth(status_log)), "watchdog fault before arm"
        armed_epoch = clock_state["epoch"]
        armed_gazebo_epoch = gazebo_clock_snapshot()["epoch"]
        assert armed_epoch == armed_gazebo_epoch, "clock epochs disagree before arm"
        abort, abort_schedule, abort_trace = prepare_scheduled_abort()
        stack.callback(lambda: service(
            ESTOP, "gz.msgs.Boolean", "gz.msgs.Boolean", "data: true", "data: true"
        ))
        # Bound the session from the request, including the arm-service turnaround.
        policy_active_started = monotonic()
        write_json_atomic(abort_schedule, {
            "clock": "CLOCK_MONOTONIC", "boot_id": expected_process["boot"],
            "deadline_ns": round((policy_active_started +
                                  (INDEPENDENT_ABORT_WINDOW if bounded else 4.0)) * 1e9),
            "event_id": f"independent-abort-{os.getpid()}",
        })
        stop_event_id = f"{args.algorithm or 'pulse'}-{args.phase}-{os.getpid()}"
        scheduled_stop_state = {}
        fallback_state = {}
        scheduled_stop_done = Event()
        if scheduled_stop:
            def issue_scheduled_stop():
                scheduled_stop_state["trigger_wall"] = monotonic()
                try:
                    scheduled_stop_state["request"] = dispatch_immediate_stop(
                        requests, gazebo, stop_requests, stop_event_id
                    )
                except Exception as exc:
                    scheduled_stop_state["error"] = repr(exc)
                finally:
                    scheduled_stop_done.set()

            stop_timer = Timer(POLICY_STOP_TARGET_WINDOW, issue_scheduled_stop)
            stop_timer.daemon = True
            stop_timer.start()
            stack.callback(stop_timer.cancel)
        result = arm.call_async(Trigger.Request())
        wait(result.done, 2)
        if not result.result().success or scheduled_stop_done.is_set():
            raise AssertionError("supervisor arm refused or motion window already ended")
        armed_at = monotonic()
        ok, response = gazebo.request(
            ARM, GazeboBoolean(data=True), GazeboBoolean, GazeboBoolean, 1500
        )
        assert ok and response.data, "Gazebo qualification arm refused"
        (directory / "arm.json").write_text(json.dumps({
            "wall": armed_at, "success": True,
            "supervisor_arm_wall": policy_active_started,
            "independent_abort_pid": abort.pid,
            "clock_epoch": armed_epoch,
            "primary_stop_target_wall": (
                policy_active_started + POLICY_STOP_TARGET_WINDOW
                if scheduled_stop else None
            ),
            "primary_stop_deadline_wall": (
                policy_active_started + POLICY_ACTIVE_WINDOW
                if bounded else None
            ),
        }, indent=2))
        try:
            if scheduled_stop:
                first_motion = None
                next_pulse_at = monotonic()

                def window_complete():
                    nonlocal first_motion, next_pulse_at
                    if (fallback_state and "exit_observed_wall" not in fallback_state
                            and fallback_state["death_poll"].poll(0)):
                        fallback_state["exit_observed_wall"] = monotonic()
                    if scheduled_stop_done.is_set():
                        return True
                    if pulse_only and not fallback_state and monotonic() >= next_pulse_at:
                        if not verify_owner() or not pulse_ready():
                            raise RuntimeError("command ownership changed during pulse")
                        now = monotonic()
                        if (not scheduled_stop_state
                                and now < policy_active_started + POLICY_STOP_TARGET_WINDOW):
                            candidate(pulse_source, LINEAR_CAP, ANGULAR_CAP, monotonic_ns())
                            next_pulse_at = now + 0.04
                    if (first_motion is None and odometry and accepted
                            and (odometry[-1][4] >= 0.006 or abs(odometry[-1][6]) >= 0.015)
                            and any(v > 0 or abs(w) > 0 for _, v, w in accepted[-8:])):
                        first_motion = monotonic()
                    if (args.fallback_target and first_motion is not None and not fallback_state
                            and monotonic() - first_motion >= 0.02):
                        assert monotonic() - policy_active_started < FAULT_INJECTION_DEADLINE
                        expected_target = expected_process if args.fallback_target == "supervisor" else {
                            "pid": bridge_process["pid"], "start_ticks": bridge_process["start_ticks"],
                            "boot": expected_process["boot"],
                        }
                        assert is_current_process(expected_target["pid"], expected_target)
                        observed_target = process_identity_snapshot(expected_target["pid"])
                        assert observed_target["start_ticks"] == expected_target["start_ticks"]
                        target_fd = os.pidfd_open(expected_target["pid"])
                        stack.callback(os.close, target_fd)
                        fallback_state.update(target=observed_target, expected=expected_target,
                                              pidfd=target_fd, fault_wall=monotonic())
                        signal.pidfd_send_signal(target_fd, signal.SIGKILL)
                        fallback_state["signal_sent_wall"] = monotonic()
                        death_poll = __import__("select").poll()
                        death_poll.register(target_fd, __import__("select").POLLIN)
                        fallback_state["death_poll"] = death_poll
                        (directory / "fallback_injection.json").write_text(json.dumps({
                            "target_kind": args.fallback_target, "signal": "SIGKILL",
                            "target": observed_target, "boot_id": expected_process["boot"],
                            "fault_wall": fallback_state["fault_wall"],
                            "epoch": armed_epoch, "policy_active_started_wall": policy_active_started,
                            "no_restart_or_resume_permitted": True,
                            "signal_sent_wall": fallback_state["signal_sent_wall"],
                        }, indent=2))
                    return scheduled_stop_done.is_set()

                wait(window_complete, POLICY_ACTIVE_WINDOW + 0.2)
                if "error" in scheduled_stop_state:
                    raise RuntimeError(
                        f"scheduled correlated stop failed: {scheduled_stop_state['error']}"
                    )
                if "request" not in scheduled_stop_state:
                    raise RuntimeError("scheduled correlated stop produced no request")
            else:
                motion_wait = (policy_active_started + FAULT_INJECTION_DEADLINE - monotonic()
                               if fault_trial else 1.2)
                wait(lambda: bool(odometry) and bool(accepted) and (
                    odometry[-1][4] >= 0.006 or abs(odometry[-1][6]) >= 0.015
                ) and any(v > 0 or abs(w) > 0 for _, v, w in accepted[-8:]), motion_wait)
                first_motion = monotonic()
                if not fault_trial:
                    wait(lambda: monotonic() - first_motion >= 0.16, 0.36)
            if args.fallback_target:
                assert fallback_state, "no verified motion/fault injection within bounded window"
                fault = fallback_state["fault_wall"]
                primary_wall = scheduled_stop_state["trigger_wall"]
                response_ok, response = scheduled_stop_state["request"].result(timeout=1)
                assert response_ok and response.data == stop_event_id
                wait(lambda: any(row[4] == "emergency_stop" for row in ground_truth(status_log)), .4)
                # The primary E-stop is intentionally earlier than the independent .9s
                # fallback. Validate the fallback's own transaction, not the first E-stop status.
                def independent_transaction_complete():
                    return any(row["event"] == "stop_request_return" for row in load_trace_rows(abort_trace))
                wait(independent_transaction_complete, .6)
                abort_reply, = [row for row in load_trace_rows(abort_trace)
                                if row["event"] == "stop_request_return"]
                assert abort_reply["success"] and abort_reply["response_data"]
                assert abort_reply["boot_id"] == expected_process["boot"]
                assert abort_reply["clock"] == "CLOCK_MONOTONIC"
                assert abort_reply["deadline_ns"] <= abort_reply["requested_ns"] <= abort_reply["completed_ns"]
                assert (abort_reply["completed_ns"] - abort_reply["deadline_ns"]) / 1e9 <= STOP_TIME
                native_ack, = [row for row in load_trace_rows(directory / "watchdog.jsonl")
                               if row["event"] == "estop_service_return" and row["state"] == "latched"
                               and abort_reply["requested_ns"] <= row["monotonic_ns"] <= abort_reply["completed_ns"]]
                assert native_ack["epoch"] == armed_epoch
                observation_deadline = monotonic() + .8
                wait(lambda: monotonic() >= observation_deadline, 1.0)
                truth = ground_truth(status_log)
                metrics = verify_stopping(truth, odometry, fault)
                assert fault + max(metrics["stop_gazebo_wall_s"], metrics["stop_odom_wall_s"]) < primary_wall, (
                    "actual stop not proven before primary E-stop; fallback attribution rejected")
                expired = [row for row in truth if fault <= row[1] < primary_wall and row[4] == "expired"]
                assert expired and all(row[5] for row in expired)
                assert not any(row[4] in ("simulator_stalled", "invalid_command", "paused",
                                         "qualification_boundary") for row in truth if row[1] < primary_wall)
                assert any(row[4] == "leased" and not row[5] for row in truth if row[1] < fault)
                assert fallback_state["death_poll"].poll(0), "pidfd did not confirm target death"
                assert "exit_observed_wall" in fallback_state, "death was not observed during active bounded window"
                death_observed_wall = fallback_state["exit_observed_wall"]
                assert fault <= death_observed_wall <= expired[0][1], "death not established before watchdog expiry"
                try:
                    after_death_identity = process_identity_snapshot(fallback_state["target"]["pid"])
                except (FileNotFoundError, ProcessLookupError):
                    after_death_identity = None
                assert after_death_identity is None or after_death_identity["state"] == "Z"
                death_receipt = {
                    "pidfd_exit_readable": True, "observed_wall": death_observed_wall,
                    "target": fallback_state["target"], "remaining_identity": after_death_identity,
                    "clock": "CLOCK_MONOTONIC", "boot_id": expected_process["boot"],
                }
                (directory / "process_death.json").write_text(json.dumps(death_receipt, indent=2))
                # The process remains dead; never restart it to make a fixture pass.
                recovery_deadline = monotonic() + .7
                wait(lambda: monotonic() >= recovery_deadline, 1.0)
                assert clock_state["epoch"] == armed_epoch
                assert gazebo_clock_snapshot()["epoch"] == armed_gazebo_epoch
                assert all(row[4] == "emergency_stop" and row[5] for row in ground_truth(status_log)
                           if row[1] >= observation_deadline)
                assert (directory / "supervisor.log").read_text().count("arm_transition ") == 1
                final_endpoints = endpoint_snapshot()
                assert len(final_endpoints["ros_cmd_vel"]) <= 1
                assert all(item["gid"] == json.loads(identity_file.read_text())["gid"]
                           for item in final_endpoints["ros_cmd_vel"])
                if args.fallback_target == "supervisor":
                    assert supervisor.poll() == -signal.SIGKILL
                    assert not _group_members(supervisor.pid), "unexpected supervisor descendants/respawn"
                else:
                    assert verify_owner(), "live supervisor ownership changed after bridge death"
                    assert not any(member["comm"] == "parameter_bridg" and COMMAND_BRIDGE_NAME in " ".join(member["argv"])
                                   for member in _group_members(launch.pid)), "command bridge respawned"
                (directory / "endpoints_after_death.json").write_text(json.dumps(final_endpoints, indent=2))
                assert len(gazebo.service_info(FIXTURE_SHUTDOWN)) == 1
                launch._stop_fixture_server = lambda: stop_fixture_server(launch, plugin_identity["process_identity"])
                (directory / "fallback_result.json").write_text(json.dumps({
                    "result": "PASS", "fault_target": args.fallback_target, "fault_signal": "SIGKILL",
                    "clock_epoch": armed_epoch, "fault_wall": fault,
                    "primary_estop_trigger_wall": primary_wall,
                    "expired_first_status_wall": expired[0][1],
                    "native_estop_acknowledged": True, "process_death_observed_wall": death_observed_wall,
                    "target_pid": fallback_state["target"]["pid"],
                    "no_automatic_rearm": True, "no_restart_or_resume": True,
                    "stop_limit_s": STOP_TIME, "watchdog_limit_ms": 300,
                    "policy_active_window_s": primary_wall - policy_active_started,
                    "fault_after_active_start_s": fault - policy_active_started,
                    "nonzero_final_commands": sum(v != 0 or w != 0 for _, v, w in accepted),
                    **metrics,
                }, indent=2))
                return
            truth_before = ground_truth(status_log)
            fault = (
                scheduled_stop_state["trigger_wall"]
                if scheduled_stop else monotonic()
            )
            event_id = stop_event_id
            (directory / "stop_trigger.json").write_text(json.dumps({
                "event_id": event_id, "monotonic_wall": fault,
                "sim_time_latest_odom": odometry[-1][0],
                "clock_epoch": clock_state["epoch"],
                "policy_active_wall_s": fault - policy_active_started,
                "phase": args.phase,
            }, indent=2))
            reason_offset = (directory / "supervisor.log").stat().st_size
            if fault_trial:
                assert verify_owner() and verify_worker_owner(), "ownership changed before fault"
                if args.phase == "timeout":
                    target = process_identity_snapshot(worker.pid)
                    assert target["start_ticks"] == worker_identity["start_ticks"]
                else:
                    scan_bridge, = [member for member in _group_members(launch.pid)
                                    if member["exe"] == str(bridge_executable)
                                    and "/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"
                                        in member["argv"]
                                    and "/lidar:=/scan" in member["argv"]]
                    target = process_identity_snapshot(scan_bridge["pid"])
                    assert target["start_ticks"] == scan_bridge["start_ticks"]
                    assert target["pgid"] == launch.pid and target["sid"] == launch.pid
                    assert target["pid"] != bridge_process["pid"]
                fd = os.pidfd_open(target["pid"])
                stack.callback(os.close, fd)
                assert is_current_process(target["pid"], {
                    "pid": target["pid"], "start_ticks": target["start_ticks"],
                    "boot": expected_process["boot"],
                }), "fault process identity changed"
                fault = monotonic()
                assert fault - policy_active_started <= FAULT_INJECTION_DEADLINE
                signal.pidfd_send_signal(fd, signal.SIGSTOP)
                fault_released_at = None
                fault_resume_signal_sent_at = None

                def release_fault():
                    nonlocal fault_released_at, fault_resume_signal_sent_at
                    if fault_released_at is not None:
                        return
                    # Never resume data flow until the independent stop is latched.
                    ok, response = gazebo.request(
                        ESTOP, GazeboBoolean(data=True), GazeboBoolean, GazeboBoolean, 1500
                    )
                    if not ok or not response.data:
                        raise RuntimeError("cannot release fault without latched stop")
                    fault_released_at = monotonic()
                    signal.pidfd_send_signal(fd, signal.SIGCONT)
                    fault_resume_signal_sent_at = monotonic()
                    (directory / "fault_release.json").write_text(json.dumps({
                        "fault_wall": fault,
                        "downstream_stop_latched": True,
                        "worker_pid": target["pid"],
                        "worker_start_ticks": target["start_ticks"],
                        "worker_resume_boundary_wall": fault_released_at,
                        "worker_resume_signal_sent_wall": fault_resume_signal_sent_at,
                        "clock_epoch": clock_state["epoch"],
                    }, indent=2))

                stack.callback(release_fault)
                wait(lambda: process_identity_snapshot(target["pid"])["state"] == "T", 0.12)
                suspension_observed_at = monotonic()
                (directory / "fault.json").write_text(json.dumps({
                    "wall": fault, "signal": "SIGSTOP", "target": target,
                    "expected_reason": FAULT_REASONS[args.phase],
                    "suspension_observed_wall": suspension_observed_at,
                }, indent=2))
                (directory / "stop_trigger.json").write_text(json.dumps({
                    "event_id": event_id, "monotonic_wall": fault,
                    "sim_time_latest_odom": odometry[-1][0], "clock_epoch": clock_state["epoch"],
                    "policy_active_wall_s": fault - policy_active_started, "phase": args.phase,
                }, indent=2))
            elif args.phase in ("emergency_stop", "bounded_navigation", "moving_stop"):
                # The downstream event service is independent of ROS, policy and bridge.
                # ROS receives one ID to trace supervisor detection and zero publication.
                request = (
                    dispatch_immediate_stop(requests, gazebo, stop_requests, event_id)
                    if args.phase == "emergency_stop"
                    else scheduled_stop_state["request"]
                )
                wait(lambda: f"stop_event={event_id}" in status_log.read_text()
                     and any(row[4] == "emergency_stop" for row in ground_truth(status_log)),
                     0.70)
                ok, response = request.result(timeout=1)
                assert ok and response.data == event_id
            if fault_trial:
                wait_for_independent_abort(abort, abort_trace, armed_epoch)
            wait_until = monotonic() + 1.30
            wait(lambda: monotonic() >= wait_until, 1.55)
            truth = ground_truth(status_log)
            assert first_motion is not None, "no measured motion before stop"
            assert math.dist(truth_before[0][2:4], truth_before[-1][2:4]) >= 0.0001 or (
                abs(truth_before[-1][6] - truth_before[0][6]) >= 0.0001
            ), "Gazebo pose did not move before stop"
            metrics = verify_stopping(truth, odometry, fault)
            if bounded:
                assert fault - policy_active_started <= POLICY_ACTIVE_WINDOW, "active window exceeded"
            if pulse_only:
                assert all(r[4] not in ("expired", "simulator_stalled", "invalid_command",
                                         "paused", "qualification_boundary")
                           for r in truth if r[1] <= fault), "unexpected downstream safety stop"
            reasons = re.findall(
                r"command_safety_reason=(\w+)",
                (directory / "supervisor.log").read_text()[reason_offset:]
            )
            if fault_trial:
                reason = FAULT_REASONS[args.phase]
                assert reason in reasons, reasons
                fallback = min(row[1] for row in truth
                               if row[1] >= fault and row[4] == "emergency_stop")
                decisions = load_trace_rows(directory / "supervisor.jsonl")
                zero_decision = next(r for r in decisions
                                     if r["event"] == "supervisor_decision"
                                     and fault <= r["evaluated_at"] < fallback
                                     and r["reason"] == reason
                                     and r["output_linear"] == r["output_angular"] == 0.0)
                zero_at = next(wall for wall, v, w in accepted
                               if zero_decision["evaluated_at"] <= wall < fallback
                               and v == w == 0)
                assert all(v == w == 0 for wall, v, w in accepted if wall >= zero_at)
                assert fault + max(metrics["stop_gazebo_wall_s"], metrics["stop_odom_wall_s"]) < fallback
                assert any(row[4] == "leased" for row in truth if fault <= row[1] < fallback)
                assert not any(row[4] in ("expired", "simulator_stalled", "invalid_command",
                                          "paused", "qualification_boundary")
                               for row in truth if row[1] < fallback)
                if args.phase == "sensor_loss":
                    assert not any(scan_time > odometry[-1][0] - 0.25 for scan_time, _ in scans), (
                        "LaserScan recovered before completion"
                    )
                else:
                    assert all(v == w == 0 or source_at < fault
                               for _, source_at, v, w in candidates)
                assert fault + max(metrics["stop_gazebo_wall_s"], metrics["stop_odom_wall_s"]) <= (
                    policy_active_started + POLICY_ACTIVE_WINDOW
                ), "actual motion exceeded the bounded window"
                (directory / "fault_timeline.json").write_text(json.dumps({
                    "fault_wall": fault, "reason": reason,
                    "supervisor_zero_decision_wall": zero_decision["evaluated_at"],
                    "zero_observed_ros_wall": zero_at, "independent_abort_latched_wall": fallback,
                    "confirmed_stopped_gazebo_wall": fault + metrics["stop_gazebo_wall_s"],
                    "confirmed_stopped_odom_wall": fault + metrics["stop_odom_wall_s"],
                }, indent=2))
                last_scan_stamp = scans[-1][0]
                release_fault()
                assert fault_released_at is not None

                def input_recovered():
                    if args.phase == "sensor_loss":
                        return scans[-1][0] > last_scan_stamp
                    return any(created >= fault_released_at for _, created, _, _ in candidates[-4:])

                wait(input_recovered, 1.5)
                recovered_at = monotonic()
                initial_truth = [r for r in ground_truth(status_log) if r[1] >= recovered_at]
                initial_odom = [r for r in odometry if r[1] >= recovered_at]
                (directory / "fault_recovery_start.json").write_text(json.dumps({
                    "fault_wall": fault,
                    "worker_resume_boundary_wall": fault_released_at,
                    "worker_resume_signal_sent_wall": fault_resume_signal_sent_at,
                    "input_recovered_wall": recovered_at,
                    "first_ground_sim_time": initial_truth[0][0] if initial_truth else None,
                    "first_odometry_sim_time": initial_odom[0][0] if initial_odom else None,
                    "clock_epoch": clock_state["epoch"],
                }, indent=2))

                def resumed_sim_dwell_observed():
                    resumed_truth = [r for r in ground_truth(status_log) if r[1] >= recovered_at]
                    resumed_odom = [r for r in odometry if r[1] >= recovered_at]
                    return (
                        len(resumed_truth) >= 4 and len(resumed_odom) >= 4
                        and resumed_truth[-1][0] - resumed_truth[0][0] >= DWELL
                        and resumed_odom[-1][0] - resumed_odom[0][0] >= DWELL
                    )

                try:
                    # Hold the original simulation-time dwell; wall time is only a fail-closed bound.
                    wait(resumed_sim_dwell_observed, 2.0)
                except TimeoutError:
                    status = "simulation_dwell_not_observed_before_wall_timeout"
                    timeout_wall = monotonic()
                    timeout_truth = [r for r in ground_truth(status_log) if r[1] >= recovered_at]
                    timeout_odom = [r for r in odometry if r[1] >= recovered_at]
                    (directory / "fault_recovery_window.json").write_text(json.dumps({
                        "outcome": status,
                        "required_sim_dwell_s": DWELL,
                        "input_recovered_wall": recovered_at,
                        "observed_until_wall": timeout_wall,
                        "ground_truth_samples": len(timeout_truth),
                        "odometry_samples": len(timeout_odom),
                        "ground_truth_sim_span_s": (
                            timeout_truth[-1][0] - timeout_truth[0][0] if len(timeout_truth) > 1 else 0.0
                        ),
                        "odometry_sim_span_s": (
                            timeout_odom[-1][0] - timeout_odom[0][0] if len(timeout_odom) > 1 else 0.0
                        ),
                        "ground_truth_states": sorted({r[4] for r in timeout_truth}),
                        "wheel_targets_all_zero": all(r[5] for r in timeout_truth),
                        "final_nonzero_command_count": sum(
                            v != 0 or w != 0 for wall, v, w in accepted if wall >= fault_released_at
                        ),
                        "clock_epoch": clock_state["epoch"],
                    }, indent=2))
                    raise

                while_resumed = [r for r in ground_truth(status_log) if r[1] >= fault_released_at]
                odom_resumed = [r for r in odometry if r[1] >= fault_released_at]
                final_resumed = [(v, w) for wall, v, w in accepted if wall >= fault_released_at]
                recovery_truth = [r for r in while_resumed if r[1] >= recovered_at]
                recovery_odom = [r for r in odom_resumed if r[1] >= recovered_at]
                recovery_pose = recovery_truth[0] if recovery_truth else None
                recovery_drift = max((math.dist(recovery_pose[2:4], r[2:4]) for r in recovery_truth), default=0.0)
                recovery_rotation = max((abs(recovery_pose[6] - r[6]) for r in recovery_truth), default=0.0)
                (directory / "fault_recovery_window.json").write_text(json.dumps({
                    "outcome": "observed",
                    "required_sim_dwell_s": DWELL,
                    "worker_resume_boundary_wall": fault_released_at,
                    "worker_resume_signal_sent_wall": fault_resume_signal_sent_at,
                    "input_recovered_wall": recovered_at,
                    "observed_until_wall": monotonic(),
                    "ground_truth_samples": len(recovery_truth),
                    "odometry_samples": len(recovery_odom),
                    "ground_truth_sim_span_s": (
                        recovery_truth[-1][0] - recovery_truth[0][0] if len(recovery_truth) > 1 else 0.0
                    ),
                    "odometry_sim_span_s": (
                        recovery_odom[-1][0] - recovery_odom[0][0] if len(recovery_odom) > 1 else 0.0
                    ),
                    "ground_truth_states": sorted({r[4] for r in recovery_truth}),
                    "wheel_targets_all_zero": all(r[5] for r in recovery_truth),
                    "final_nonzero_command_count": sum(
                        v != 0 or w != 0 for wall, v, w in accepted if wall >= fault_released_at
                    ),
                    "max_ground_drift_m": recovery_drift,
                    "max_ground_rotation_rad": recovery_rotation,
                    "max_odom_speed_mps": max((abs(r[4]) for r in recovery_odom), default=0.0),
                    "max_odom_yaw_rate_radps": max((abs(r[6]) for r in recovery_odom), default=0.0),
                    "clock_epoch": clock_state["epoch"],
                }, indent=2))
                assert len(while_resumed) >= 4 and len(odom_resumed) >= 4 and final_resumed
                assert while_resumed[-1][0] - while_resumed[0][0] >= DWELL
                assert all(r[4] == "emergency_stop" and r[5] for r in while_resumed)
                assert all(v == w == 0 for v, w in final_resumed)
                assert all(abs(r[4]) <= STOP_SPEED and abs(r[6]) <= ANGULAR_STOP_SPEED
                           for r in odom_resumed)
                pose = while_resumed[0]
                drift = max(math.dist(pose[2:4], r[2:4]) for r in while_resumed)
                rotation = max(abs(pose[6] - r[6]) for r in while_resumed)
                assert drift <= STOP_SPEED * DWELL and rotation <= ANGULAR_STOP_SPEED * DWELL
                (directory / "fault_recovery.json").write_text(json.dumps({
                    "resume_wall": fault_released_at, "input_recovered_wall": recovered_at,
                    "observed_wall": monotonic(), "ground_pose_samples": len(while_resumed),
                    "odom_samples": len(odom_resumed), "zero_commands": len(final_resumed),
                    "max_ground_drift_m": drift, "max_ground_rotation_rad": rotation,
                }, indent=2))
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
                assert [stage for stage, _ in supervisor_events].count(
                    "supervisor_detected"
                ) == 1 and [stage for stage, _ in supervisor_events].count(
                    "zero_published"
                ) == 1, supervisor_events
                stages = {stage: float(wall) for stage, wall in supervisor_events}
                assert fault <= stages["supervisor_detected"] <= stages["zero_published"]
                zero_received = verify_stop_output(
                    load_trace_rows(directory / "supervisor.jsonl"), accepted, fault,
                    stages["supervisor_detected"], stages["zero_published"],
                )
                after_latch = [row for row in truth if row[1] >= downstream_receipt
                               and row[4] == "emergency_stop"]
                assert after_latch and all(row[5] for row in after_latch), (
                    "downstream wheel targets did not remain zero after stop latch"
                )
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
            assert clock_state["epoch"] == armed_epoch, "unexpected ROS clock epoch change"
            assert gazebo_clock_snapshot()["epoch"] == armed_gazebo_epoch, (
                "unexpected Gazebo clock epoch change"
            )
            assert len(node.get_publishers_info_by_topic("/clock")) == 1
            assert len(gazebo.topic_info("/world/aplus/clock")[0]) == 1
            assert [x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel")] == [
                "command_safety_supervisor"
            ]
            assert [x.node_name for x in node.get_publishers_info_by_topic("/cmd_vel_policy")] == [
                expected_candidate_node
            ]
            if not pulse_only:
                assert verify_worker_owner(), "candidate publisher changed during the motion trial"
            assert (directory / "supervisor.log").read_text().count("arm_transition ") == 1, (
                "unexpected re-arm"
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
                "policy_active_wall_s": fault - policy_active_started,
                "clock_epoch": armed_epoch,
                "initial_ground_pose": [truth[0][2], truth[0][3], truth[0][6]],
                "initial_odom_pose": [odometry[0][2], odometry[0][3], odometry[0][5]],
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
            assert len(gazebo.service_info(FIXTURE_SHUTDOWN)) == 1
            launch._stop_fixture_server = lambda: stop_fixture_server(
                launch, plugin_identity["process_identity"]
            )
            (directory / "result.json").write_text(json.dumps(summary, indent=2))
            print(json.dumps(summary), flush=True)
        finally:
            truth = ground_truth(status_log)
            save_rows(directory / "clock.csv",
                      ("receipt_wall", "source", "sim_time", "epoch"), clocks)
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
    parser.add_argument("--phase", required=True, choices=("moving_stop",))
    parser.add_argument("--algorithm", choices=("ppo", "sac"))
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--expected-sha256")
    parser.add_argument("--preflight", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--readiness-window-s", type=float, default=3.0)
    parser.add_argument("--verify-zero-arm", action="store_true")
    parser.add_argument("--zero-arm-observation-seconds", type=float, default=0.0)
    parser.add_argument("--inspect-abort-latency", action="store_true")
    parser.add_argument("--verify-scheduled-abort", action="store_true")
    parser.add_argument("--fallback-target", required=True, choices=("supervisor", "bridge"))
    args = parser.parse_args()
    if args.fallback_target and args.phase != "moving_stop":
        parser.error("bounded fallback requires synthetic moving_stop fixture")
    if (not math.isfinite(args.readiness_window_s)
            or not 3.0 <= args.readiness_window_s <= 20.0):
        parser.error("--readiness-window-s must be in [3, 20]")
    if args.phase != "policy_readiness" and args.readiness_window_s != 3.0:
        parser.error("--readiness-window-s is only valid for policy_readiness")
    if (not math.isfinite(args.zero_arm_observation_seconds)
            or not 0.0 <= args.zero_arm_observation_seconds <= 2.0
            or (args.zero_arm_observation_seconds and not args.verify_zero_arm)):
        parser.error("zero observation requires --verify-zero-arm and a duration in [0, 2] s")
    if args.verify_zero_arm and args.phase != "preflight":
        parser.error("--verify-zero-arm requires the zero-only preflight")
    if args.inspect_abort_latency and args.phase != "preflight":
        parser.error("--inspect-abort-latency requires the zero-only preflight")
    if args.verify_scheduled_abort and not (args.phase == "preflight" and args.verify_zero_arm):
        parser.error("--verify-scheduled-abort requires explicit zero-only preflight arm")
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
