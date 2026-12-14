"""B1a zero-only integration probe. Run with the isolated ROS/Gazebo environment."""

import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import re
import signal
import shutil
import subprocess
import sys
from time import monotonic, monotonic_ns, sleep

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


def _lifecycle(child, event, **fields):
    path = getattr(child, "_lifecycle_path", None)
    if path is None:
        return
    record = {"event": event, "pid": child.pid, "pgid": child.pid,
              "monotonic_ns": monotonic_ns(),
              "boot_id": getattr(child, "_shutdown_boot_id", None), **fields}
    with path.open("a", encoding="utf-8") as file:
        file.write(json.dumps(record) + "\n")
        file.flush()
        os.fsync(file.fileno())


def _group_members(pgid):
    members = []
    for path in Path("/proc").iterdir():
        if not path.name.isdigit():
            continue
        try:
            values = (path / "stat").read_text().rsplit(")", 1)[1].split()
            if int(values[2]) == pgid:
                pid = int(path.name)
                status = {}
                for line in (path / "status").read_text().splitlines():
                    key, _, value = line.partition(":")
                    if key in ("NSpid", "NStgid"):
                        status[key.lower()] = value.strip()
                try:
                    argv = [item.decode("utf-8", "replace") for item in
                            (path / "cmdline").read_bytes().rstrip(b"\0").split(b"\0")]
                except OSError:
                    argv = []
                try:
                    executable = str((path / "exe").resolve())
                except OSError:
                    executable = None
                try:
                    comm = (path / "comm").read_text().strip()
                except OSError:
                    comm = None
                members.append({"pid": pid, "state": values[0],
                                "start_ticks": values[19], "ppid": int(values[1]),
                                "pgid": int(values[2]), "sid": int(values[3]),
                                "comm": comm, "exe": executable, "argv": argv, **status})
        except (OSError, ValueError, IndexError):
            continue
    return members


def _thread_diagnostics(pgid, lifecycle_path=None):
    """Capture best-effort wait state and selected /proc stacks before escalation."""
    stack_targets = {}
    if lifecycle_path is not None:
        try:
            for line in lifecycle_path.read_text().splitlines():
                try:
                    event = json.loads(line)
                except ValueError:
                    continue
                pid = event.get("pid")
                targets = stack_targets.setdefault(pid, set())
                if event.get("event") == "diagnostic_ready":
                    targets.add(pid)
                elif event.get("event") == "writer_thread_started":
                    targets.add(event.get("writer_tid"))
        except OSError:
            pass
    processes = []
    for member in _group_members(pgid):
        task_root = Path("/proc") / str(member["pid"]) / "task"
        threads = []
        try:
            task_paths = sorted(task_root.iterdir(), key=lambda path: int(path.name))
        except (OSError, ValueError):
            task_paths = []
        for task in task_paths:
            try:
                fields = {}
                for line in (task / "status").read_text().splitlines():
                    key, _, value = line.partition(":")
                    if key in ("Name", "State", "NSpid", "NStgid"):
                        fields[key.lower()] = value.strip()
                try:
                    wchan = (task / "wchan").read_text().strip()
                except OSError as exc:
                    wchan = f"unavailable:{type(exc).__name__}"
                try:
                    syscall = (task / "syscall").read_text().strip()
                except OSError as exc:
                    syscall = f"unavailable:{type(exc).__name__}"
                tid = int(task.name)
                row = {"tid": tid, **fields, "wchan": wchan, "syscall": syscall}
                if tid in stack_targets.get(member["pid"], set()):
                    try:
                        row["kernel_stack"] = (task / "stack").read_text()
                        row["kernel_stack_status"] = "captured"
                    except OSError as exc:
                        row["kernel_stack"] = None
                        row["kernel_stack_status"] = f"unavailable:{type(exc).__name__}:{exc.errno}"
                threads.append(row)
            except (OSError, ValueError):
                continue
        processes.append({**member, "threads": threads})
    try:
        boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        boot_id = None
    return {"clock": "CLOCK_MONOTONIC", "monotonic_ns": monotonic_ns(),
            "boot_id": boot_id, "processes": processes}


def process(stack, path, *args, shutdown_command=None):
    log = stack.enter_context(path.open("w", encoding="utf-8"))
    child = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    child._shutdown_command = tuple(shutdown_command) if shutdown_command else None
    child._shutdown_boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    child._group_start_ticks = next((member["start_ticks"] for member in _group_members(child.pid)
                                    if member["pid"] == child.pid), None)
    child._lifecycle_path = path.with_suffix(path.suffix + ".lifecycle.jsonl")
    lifecycle_trace = os.environ.get("ROBOT_APLUS_LIFECYCLE_TRACE_PATH")
    child._watchdog_lifecycle_path = Path(lifecycle_trace) if shutdown_command and lifecycle_trace else None
    _lifecycle(child, "started", command=list(args),
               boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
               members=_group_members(child.pid))
    stack.callback(stop, child)
    return child


def _matches_shutdown_command(pid, expected):
    argv = (Path("/proc") / str(pid) / "cmdline").read_bytes().rstrip(b"\0").split(b"\0")
    argv = tuple(item.decode("utf-8") for item in argv)
    if argv[:len(expected)] != expected and argv[1:len(expected)+1] != expected:
        return False
    expected_executable = Path(expected[0]).resolve()
    with expected_executable.open("rb") as file:
        header = file.read(256)
    if header.startswith(b"#!"):
        interpreter = header.splitlines()[0][2:].strip().split()[0].decode("utf-8")
        expected_executable = Path(interpreter).resolve()
    return (Path("/proc") / str(pid) / "exe").resolve() == expected_executable


def _signal_shutdown(child):
    expected = getattr(child, "_shutdown_command", None)
    if expected is None:
        os.killpg(child.pid, signal.SIGINT)
        _lifecycle(child, "signal_sent", signal="SIGINT", scope="group")
        return
    # timeout owns the independent expiry/group-kill fallback. During normal
    # shutdown, signal only its verified CLI child; ROS launch forwards once.
    try:
        boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        if boot_id != child._shutdown_boot_id or child.poll() is not None:
            raise ValueError("wrapper lifecycle changed")
        members = _group_members(child.pid)
        wrapper = next((member for member in members if member["pid"] == child.pid), None)
        if wrapper is None or wrapper["start_ticks"] != child._group_start_ticks:
            raise ValueError("wrapper process identity changed")
        owners = []
        for member in members:
            if member["ppid"] != child.pid or member["sid"] != child.pid or member["state"] == "Z":
                continue
            if _matches_shutdown_command(member["pid"], expected):
                owners.append(member)
        if len(owners) != 1:
            raise ValueError(f"expected one shutdown owner, observed {len(owners)}")
        owner = owners[0]
        fd = os.pidfd_open(owner["pid"])
        try:
            current = next((member for member in _group_members(child.pid)
                            if member["pid"] == owner["pid"]), None)
            if (current is None or current["state"] == "Z"
                    or any(current[key] != owner[key] for key in ("pid", "ppid", "sid", "start_ticks"))
                    or not _matches_shutdown_command(owner["pid"], expected)):
                raise ValueError("shutdown owner lifecycle changed")
            signal.pidfd_send_signal(fd, signal.SIGINT)
            _lifecycle(child, "signal_sent", signal="SIGINT", scope="launch_owner",
                       target_pid=owner["pid"], target_start_ticks=owner["start_ticks"],
                       target_pgid=owner["pgid"], target_sid=owner["sid"],
                       signal_call_returned=True, expected_command=list(expected))
        finally:
            os.close(fd)
    except (OSError, ValueError) as exc:
        # Never fall back to an unverified graceful signal. The existing
        # bounded group SIGKILL path below remains available and is a FAIL.
        _lifecycle(child, "shutdown_owner_unverified", reason=str(exc))


def stop(child):
    # Signal only the process group created for this probe. Persist the wait outcome.
    collector = {"pid": os.getpid(), "pgid": os.getpgid(0), "sid": os.getsid(0)}
    _lifecycle(child, "stop_requested", returncode=child.poll(), collector=collector,
               members=_group_members(child.pid))
    cooperative_stop = getattr(child, "_stop_fixture_server", None)
    cooperative_start = None
    cooperative_error = None
    if cooperative_stop is not None:
        cooperative_start = monotonic_ns()
        _lifecycle(child, "fixture_server_stop_requested")
        try:
            cooperative_stop()
            _lifecycle(child, "fixture_server_exited")
        except Exception as exc:
            cooperative_error = exc
            _lifecycle(child, "fixture_server_stop_failed", error=str(exc))
    try:
        _signal_shutdown(child)
    except ProcessLookupError:
        _lifecycle(child, "group_already_gone", returncode=child.poll())

    # The unchanged 7 s grace begins immediately after the verified SIGINT-send
    # attempt. ROS launch's internal escalation timers are recorded separately.
    grace_started_ns = monotonic_ns()
    grace_deadline_ns = (cooperative_start or grace_started_ns) + 7_000_000_000
    snapshot_ns = grace_started_ns + 6_000_000_000
    _lifecycle(child, "grace_started", grace_started_monotonic_ns=grace_started_ns,
               grace_deadline_monotonic_ns=grace_deadline_ns, timeout_s=7,
               origin="fixture_server_stop" if cooperative_start else "after_verified_signal_send",
               cooperative_start_ns=cooperative_start, ros_launch_sigterm_default_s=5,
               ros_launch_sigkill_default_s=5)
    snapshot_done = False
    code = None
    while monotonic_ns() < grace_deadline_ns:
        code = child.poll()
        active = [member for member in _group_members(child.pid)
                  if member["state"] != "Z"]
        if code is not None and not active:
            break
        if not snapshot_done and monotonic_ns() >= snapshot_ns and active:
            snapshot_started_ns = monotonic_ns()
            diagnostics = _thread_diagnostics(child.pid, child._watchdog_lifecycle_path)
            _lifecycle(child, "pre_escalation_snapshot",
                       snapshot_started_monotonic_ns=snapshot_started_ns,
                       snapshot_finished_monotonic_ns=monotonic_ns(),
                       thread_diagnostics=diagnostics)
            snapshot_done = True
        sleep(0.02)
    else:
        _lifecycle(child, "wait_timeout", timeout_s=7,
                   grace_deadline_monotonic_ns=grace_deadline_ns,
                   deadline_overrun_before_signal_ns=max(0, monotonic_ns() - grace_deadline_ns),
                   snapshot_complete=snapshot_done,
                   members=_group_members(child.pid))
        try:
            os.killpg(child.pid, signal.SIGKILL)
            _lifecycle(child, "signal_sent", signal="SIGKILL", scope="launch_process_group",
                       target_pgid=child.pid, signal_call_returned=True,
                       deadline_overrun_ns=max(0, monotonic_ns() - grace_deadline_ns))
        except ProcessLookupError:
            _lifecycle(child, "group_already_gone", returncode=child.poll())
    code = child.wait(timeout=3)
    _lifecycle(child, "wait_returned", returncode=code)
    deadline = monotonic() + 3
    while monotonic() < deadline:
        members = _group_members(child.pid)
        if not any(member["state"] != "Z" for member in members):
            break
        sleep(0.02)
    members = _group_members(child.pid)
    _lifecycle(child, "cleanup_complete", returncode=child.returncode,
               members=members,
               active_members=[member for member in members if member["state"] != "Z"])
    if cooperative_error is not None:
        raise RuntimeError("fixture server shutdown failed") from cooperative_error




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
                         "gui:=false", "world:=baseline",
                         shutdown_command=(shutil.which("ros2"), "launch"))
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
