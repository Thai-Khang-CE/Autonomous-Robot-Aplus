#!/usr/bin/env python3
"""Zero-command Gazebo world readiness check for one validation scenario."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

from robot_aplus_rl.navigation_readiness import (
    parse_watchdog_status,
    watchdog_status_is_ready,
)


INVALID_WATCHDOG_STATES = {
    "expired", "simulator_stalled", "invalid_command", "paused",
    "qualification_boundary", "emergency_stop",
}


class WorldObserver(Node):
    MAX_FRESHNESS_S = 0.300
    MIN_SIM_PROGRESS_S = 0.010
    MIN_STABLE_EPOCH_S = 2.0

    def __init__(self, *, launch_started_at: float, boot_id: str) -> None:
        super().__init__("stage_c_world_readiness_observer")
        self.started = time.monotonic()
        self.launch_started_at = launch_started_at
        self.boot_id = boot_id
        self.epoch_started_wall = launch_started_at
        self.epoch_stable_since = launch_started_at
        self.clock_wall = None
        self.clock_sim = None
        self.clock_sim_min = None
        self.clock_sim_max = None
        self.clock_messages = 0
        self.clock_rewinds = 0
        self.scan_wall = None
        self.scan_sim = None
        self.scan_messages = 0
        self.scan_count = 0
        self.scan_finite = 0
        self.scan_infinite = 0
        self.scan_nan = 0
        self.scan_min = None
        self.odom_wall = None
        self.odom_sim = None
        self.odom_messages = 0
        self.odom_x = None
        self.odom_y = None
        self.odom_linear = None
        self.odom_yaw_rate = None
        self.tf_wall = None
        self.tf_messages = 0
        self.tf_frames = set()
        self.watchdog_wall = None
        self.watchdog_messages = 0
        self.watchdog_status_raw = None
        self.watchdog_status = None
        self.watchdog_epoch = None
        self.watchdog_epoch_changes = []
        self.watchdog_pid = None
        self.watchdog_pid_changed = False
        self.watchdog_boot_mismatch = False
        self.watchdog_source_before_launch = False
        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 10)
        self.create_subscription(
            String, "/model/robot_aplus/command_watchdog/status", self.on_watchdog, 10
        )

    def on_clock(self, message: Clock) -> None:
        now = time.monotonic()
        stamp = message.clock.sec + message.clock.nanosec / 1e9
        if self.clock_sim is not None and stamp < self.clock_sim:
            self.clock_rewinds += 1
        self.clock_sim = stamp
        self.clock_sim_min = stamp if self.clock_sim_min is None else min(self.clock_sim_min, stamp)
        self.clock_sim_max = stamp if self.clock_sim_max is None else max(self.clock_sim_max, stamp)
        self.clock_messages += 1
        self.clock_wall = now

    def on_scan(self, message: LaserScan) -> None:
        self.scan_wall = time.monotonic()
        self.scan_sim = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        self.scan_messages += 1
        finite = [value for value in message.ranges if math.isfinite(value)]
        self.scan_count = len(message.ranges)
        self.scan_finite = len(finite)
        self.scan_infinite = sum(math.isinf(value) for value in message.ranges)
        self.scan_nan = sum(math.isnan(value) for value in message.ranges)
        self.scan_min = min(finite) if finite else None

    def on_odom(self, message: Odometry) -> None:
        self.odom_wall = time.monotonic()
        self.odom_sim = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        self.odom_messages += 1
        self.odom_x = message.pose.pose.position.x
        self.odom_y = message.pose.pose.position.y
        self.odom_linear = message.twist.twist.linear.x
        self.odom_yaw_rate = message.twist.twist.angular.z

    def on_tf(self, message: TFMessage) -> None:
        self.tf_wall = time.monotonic()
        self.tf_messages += 1
        self.tf_frames.update(
            (item.header.frame_id, item.child_frame_id) for item in message.transforms
        )

    def on_watchdog(self, message: String) -> None:
        now = time.monotonic()
        parsed = parse_watchdog_status(message.data)
        self.watchdog_wall = now
        self.watchdog_messages += 1
        self.watchdog_status_raw = message.data
        self.watchdog_status = parsed
        if parsed is None:
            return
        if parsed.boot_id != self.boot_id:
            self.watchdog_boot_mismatch = True
        if parsed.source_wall_s < self.launch_started_at:
            self.watchdog_source_before_launch = True
        if self.watchdog_pid is None:
            self.watchdog_pid = parsed.process_id
        elif parsed.process_id != self.watchdog_pid:
            self.watchdog_pid_changed = True
        if self.watchdog_epoch is None:
            self.watchdog_epoch = parsed.epoch
            self.epoch_started_wall = self.launch_started_at
            self.epoch_stable_since = now
        elif parsed.epoch != self.watchdog_epoch:
            self.watchdog_epoch_changes.append({
                "wall_s": now,
                "source_wall_s": parsed.source_wall_s,
                "previous_epoch": self.watchdog_epoch,
                "new_epoch": parsed.epoch,
            })
            self.watchdog_epoch = parsed.epoch
            self.epoch_started_wall = parsed.source_wall_s
            self.epoch_stable_since = now
            self.clock_wall = None
            self.scan_wall = None
            self.odom_wall = None
            self.tf_wall = None
            self.tf_frames.clear()

    def _wall_ages(self, now: float) -> dict:
        values = {
            "clock": self.clock_wall,
            "scan": self.scan_wall,
            "odom": self.odom_wall,
            "tf": self.tf_wall,
            "watchdog_receive": self.watchdog_wall,
        }
        return {
            f"{name}_wall_age_s": None if value is None else now - value
            for name, value in values.items()
        }

    def readiness_failures(self, now: float | None = None) -> list[str]:
        now = time.monotonic() if now is None else now
        failures = []
        if self.clock_messages < 2 or self.clock_sim_min is None or self.clock_sim_max is None:
            failures.append("clock_not_observed_repeatedly")
        elif self.clock_sim_max - self.clock_sim_min < self.MIN_SIM_PROGRESS_S:
            failures.append("simulation_clock_did_not_advance")
        if self.scan_messages < 2 or self.scan_count != 360:
            failures.append("scan_not_observed_repeatedly_or_wrong_ray_count")
        if self.odom_messages < 2:
            failures.append("odometry_not_observed_repeatedly")
        if self.tf_messages < 2 or not self.tf_frames:
            failures.append("tf_not_observed_repeatedly")
        if self.clock_rewinds:
            failures.append("simulation_clock_rewound")
        ages = self._wall_ages(now)
        for name, age in ages.items():
            if age is None or age < 0.0 or age > self.MAX_FRESHNESS_S:
                failures.append(f"{name}_data_not_fresh")
        if self.watchdog_status is None:
            failures.append("watchdog_status_missing_or_malformed")
        elif not watchdog_status_is_ready(
            self.watchdog_status,
            now_wall_s=now,
            expected_boot_id=self.boot_id,
            expected_epoch=self.watchdog_epoch,
            epoch_started_wall_s=self.epoch_started_wall,
            max_age_s=self.MAX_FRESHNESS_S,
        ):
            failures.append("watchdog_status_not_fresh_safe_current_epoch")
        if self.watchdog_boot_mismatch or self.watchdog_source_before_launch:
            failures.append("watchdog_clock_domain_or_launch_epoch_mismatch")
        if self.watchdog_pid_changed:
            failures.append("watchdog_process_identity_changed")
        if self.watchdog_pid is not None and not Path(f"/proc/{self.watchdog_pid}").exists():
            failures.append("watchdog_process_not_alive")
        if (
            self.watchdog_epoch is not None
            and now - self.epoch_stable_since < self.MIN_STABLE_EPOCH_S
        ):
            failures.append("watchdog_epoch_not_stable_for_observation_window")
        if self.watchdog_status is not None and self.watchdog_status.state not in {
            "awaiting_command", "zero_only"
        }:
            failures.append(f"watchdog_unsafe_state:{self.watchdog_status.state}")
        if self.watchdog_status is not None and not self.watchdog_status.wheel_targets_zero:
            failures.append("watchdog_wheel_targets_not_zero")
        return failures

    def ready(self) -> bool:
        return time.monotonic() - self.started >= self.MIN_STABLE_EPOCH_S and not self.readiness_failures()

    def summary(self) -> dict:
        now = time.monotonic()
        status = self.watchdog_status
        return {
            "monotonic_clock": "CLOCK_MONOTONIC",
            "monotonic_boot_id": self.boot_id,
            "launch_started_wall_s": self.launch_started_at,
            "watchdog_epoch": self.watchdog_epoch,
            "watchdog_epoch_changes": list(self.watchdog_epoch_changes),
            "watchdog_process_id": self.watchdog_pid,
            "watchdog_source_wall_s": None if status is None else status.source_wall_s,
            "watchdog_source_wall_age_s": (
                None if status is None else now - status.source_wall_s
            ),
            "watchdog_status_raw": self.watchdog_status_raw,
            "clock_sim_time_s": self.clock_sim,
            "clock_sim_span_s": (
                None if self.clock_sim_min is None else self.clock_sim_max - self.clock_sim_min
            ),
            "clock_message_count": self.clock_messages,
            "clock_epoch_rewinds": self.clock_rewinds,
            "scan_message_count": self.scan_messages,
            "scan_sim_time_s": self.scan_sim,
            "scan_range_count": self.scan_count,
            "scan_finite_count": self.scan_finite,
            "scan_positive_infinity_count": self.scan_infinite,
            "scan_nan_count": self.scan_nan,
            "scan_min_finite_m": self.scan_min,
            "odometry_message_count": self.odom_messages,
            "odometry_sim_time_s": self.odom_sim,
            "odometry_pose_xy_m": [self.odom_x, self.odom_y],
            "odometry_velocity": [self.odom_linear, self.odom_yaw_rate],
            "tf_message_count": self.tf_messages,
            "tf_frames": sorted([list(pair) for pair in self.tf_frames]),
            "wall_ages_s": self._wall_ages(now),
            "readiness_failures": self.readiness_failures(now),
            "observation_wall_s": now - self.started,
        }

def _process_group_members(group_id: int) -> list[dict]:
    members = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat = entry.joinpath("stat").read_text(encoding="utf-8").rsplit(")", 1)[1].split()
            pid = int(entry.name)
            state = stat[0]
            process_group = int(stat[2])
            session_id = int(stat[3])
            start_ticks = stat[19]
            command_line = [
                item.decode("utf-8", "replace")
                for item in entry.joinpath("cmdline").read_bytes().rstrip(b"\0").split(b"\0")
            ]
        except (OSError, ValueError, IndexError):
            continue
        if process_group == group_id:
            members.append({
                "pid": pid,
                "state": state,
                "process_group": process_group,
                "session_id": session_id,
                "start_ticks": start_ticks,
                "command_line": command_line,
            })
    return members


def _same_process_is_running(identity: dict) -> bool:
    entry = Path(f"/proc/{identity['pid']}")
    try:
        stat = entry.joinpath("stat").read_text(encoding="utf-8").rsplit(")", 1)[1].split()
        return stat[0] != "Z" and stat[19] == identity["start_ticks"]
    except (OSError, ValueError, IndexError):
        return False


def _signal_owned_group(group_id: int, identities: dict[int, dict], signum: int) -> list[int]:
    sent = []
    for identity in identities.values():
        if not _same_process_is_running(identity):
            continue
        try:
            current = next(
                (item for item in _process_group_members(group_id)
                 if item["pid"] == identity["pid"]),
                None,
            )
            if current is not None and current["start_ticks"] == identity["start_ticks"]:
                os.kill(identity["pid"], signum)
                sent.append(identity["pid"])
        except ProcessLookupError:
            continue
    return sent


def _stop_process_group(proc: subprocess.Popen, cleanup_path: Path, *,
                        launch_owner_only: bool = False) -> None:
    group_id = proc.pid
    before = _process_group_members(group_id)
    identities = {item["pid"]: item for item in before}
    cleanup = {"group_id": group_id, "initial_members": before, "signals_sent": {}}
    try:
        if launch_owner_only:
            owner = identities.get(group_id)
            if owner is None or not _same_process_is_running(owner):
                raise ProcessLookupError
            pidfd = os.pidfd_open(group_id)
            try:
                if not _same_process_is_running(owner):
                    raise ProcessLookupError
                signal.pidfd_send_signal(pidfd, signal.SIGINT)
            finally:
                os.close(pidfd)
            cleanup["signals_sent"]["SIGINT"] = [group_id]
        else:
            os.killpg(group_id, signal.SIGINT)
            cleanup["signals_sent"]["SIGINT"] = [item["pid"] for item in before]
    except ProcessLookupError:
        cleanup["signals_sent"]["SIGINT"] = []
    deadline = time.monotonic() + 7.0
    while time.monotonic() < deadline and any(
        _same_process_is_running(item) for item in identities.values()
    ):
        time.sleep(0.05)

    remaining = [item for item in identities.values() if _same_process_is_running(item)]
    if remaining:
        cleanup["signals_sent"]["SIGTERM"] = _signal_owned_group(
            group_id, identities, signal.SIGTERM
        )
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and any(
            _same_process_is_running(item) for item in identities.values()
        ):
            time.sleep(0.05)

    remaining = [item for item in identities.values() if _same_process_is_running(item)]
    if remaining:
        cleanup["signals_sent"]["SIGKILL"] = _signal_owned_group(
            group_id, identities, signal.SIGKILL
        )
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and any(
            _same_process_is_running(item) for item in identities.values()
        ):
            time.sleep(0.05)

    if proc.poll() is None:
        try:
            proc.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            pass
    cleanup["remaining_live_members"] = [
        item for item in _process_group_members(group_id) if item["state"] != "Z"
    ]
    cleanup_path.write_text(json.dumps(cleanup, indent=2), encoding="utf-8")
    if cleanup["remaining_live_members"]:
        raise RuntimeError(
            "simulation process group did not terminate: "
            + json.dumps(cleanup["remaining_live_members"])
        )


def _load_validation_scenario(manifest_path: Path, scenario_id: str) -> tuple[dict, dict]:
    manifest_bytes = manifest_path.read_bytes()
    manifest = yaml.safe_load(manifest_bytes)
    matches = [row for row in manifest["scenarios"] if row["scenario_id"] == scenario_id]
    if len(matches) != 1:
        raise ValueError(f"scenario_id must resolve exactly once: {scenario_id}")
    scenario = matches[0]
    if scenario["split"] != "validation":
        raise ValueError("world readiness runner accepts validation scenarios only")
    return manifest, scenario


def verify(
    manifest_path: Path, scenario_id: str, output: Path, timeout_s: float,
    navigation_qualification: bool = False,
) -> dict:
    cleanup_path = output.with_suffix(".cleanup.json")
    launch_log = output.with_suffix(".launch.log")
    watchdog_trace = output.with_suffix(".watchdog.jsonl")
    lifecycle_trace = output.with_suffix(".watchdog_lifecycle.jsonl")
    if any(path.exists() for path in (output, cleanup_path, launch_log,
                                      watchdog_trace, lifecycle_trace)):
        raise FileExistsError(f"refusing to overwrite readiness evidence: {output}")
    if not 10 <= timeout_s <= 60:
        raise ValueError("timeout_s must be in [10, 60]")
    manifest, scenario = _load_validation_scenario(manifest_path, scenario_id)
    share = Path(get_package_share_directory("robot_aplus_simulation"))
    world_rel = Path(scenario["world_file"])
    if world_rel.parts[0] != "worlds" or ".." in world_rel.parts:
        raise ValueError("manifest world path is not an installed package world")
    world_path = (share / world_rel).resolve()
    if not world_path.is_file():
        raise FileNotFoundError(f"installed world not found: {world_path}")
    world_sha = hashlib.sha256(world_path.read_bytes()).hexdigest()
    if world_sha != scenario["world_sha256"]:
        raise ValueError("installed world SHA-256 differs from frozen manifest")

    output.parent.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env["ROS_DOMAIN_ID"] = str(160 + os.getpid() % 50)
    env["GZ_PARTITION"] = f"robot_aplus_stage_c_{os.getpid()}"
    env["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    if navigation_qualification:
        env["ROBOT_APLUS_GZ_TRACE_PATH"] = str(watchdog_trace.resolve())
        env["ROBOT_APLUS_LIFECYCLE_TRACE_PATH"] = str(lifecycle_trace.resolve())
    for name in ("ROS_STATIC_PEERS", "FASTRTPS_DEFAULT_PROFILES_FILE",
                 "FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_ENVIRONMENT_FILE",
                 "SKIP_DEFAULT_XML"):
        env.pop(name, None)
    command = [
        "ros2", "launch", "robot_aplus_simulation", "simulation.launch.py",
        f"world:={world_rel.with_suffix('').as_posix().removeprefix('worlds/')}",
        "gui:=false", "spawn_robot:=true",
        f"start_x:={scenario['start_pose']['x']}",
        f"start_y:={scenario['start_pose']['y']}",
        f"start_yaw:={scenario['start_pose']['yaw']}",
    ]
    if navigation_qualification:
        command.extend([
            "navigation_qualification:=true",
            "isolated_scan_bridge:=true",
            "isolated_command_bridge:=true",
        ])
    started_at = time.monotonic()
    with launch_log.open("w", encoding="utf-8") as log:
        proc = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True
        )
        # The observer and launched ROS processes must join the same isolated domain.
        for name in ("ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION"):
            os.environ[name] = env[name]
        os.environ.pop("ROS_STATIC_PEERS", None)
        boot_id = Path("/proc/sys/kernel/random/boot_id").read_text(encoding="utf-8").strip()
        rclpy.init()
        observer = WorldObserver(launch_started_at=started_at, boot_id=boot_id)
        try:
            deadline = started_at + timeout_s
            clock_topics = []
            contact_topics = []
            topic_query = None
            topic_query_started_at = None
            next_topic_probe = started_at
            topic_query_errors = []
            while time.monotonic() < deadline and (len(clock_topics) != 1 or not contact_topics):
                if proc.poll() is not None:
                    raise RuntimeError(f"simulation launch exited early with {proc.returncode}")
                now = time.monotonic()
                if topic_query is None and now >= next_topic_probe:
                    topic_query = subprocess.Popen(
                        ["gz", "topic", "-l"], env=env,
                        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
                    )
                    topic_query_started_at = now
                rclpy.spin_once(observer, timeout_sec=0.05)
                if topic_query is not None and topic_query.poll() is not None:
                    stdout, stderr = topic_query.communicate()
                    if topic_query.returncode == 0:
                        topics = sorted(set(stdout.splitlines()))
                        clock_topics = [
                            topic for topic in topics if topic == "/world/aplus/clock"
                        ]
                        contact_topics = [
                            topic for topic in topics
                            if topic.startswith("/stage_c/contact/")
                        ]
                    else:
                        topic_query_errors.append(stderr[-1000:])
                    topic_query = None
                    topic_query_started_at = None
                    next_topic_probe = time.monotonic() + 0.75
                elif (
                    topic_query is not None
                    and topic_query_started_at is not None
                    and now - topic_query_started_at > 8.0
                ):
                    topic_query.terminate()
                    try:
                        stdout, stderr = topic_query.communicate(timeout=1.0)
                    except subprocess.TimeoutExpired:
                        topic_query.kill()
                        stdout, stderr = topic_query.communicate()
                    topic_query_errors.append("topic discovery exceeded 8 s")
                    topic_query = None
                    topic_query_started_at = None
                    next_topic_probe = time.monotonic() + 0.75
            if topic_query is not None:
                topic_query.terminate()
                try:
                    topic_query.communicate(timeout=1.0)
                except subprocess.TimeoutExpired:
                    topic_query.kill()
                    topic_query.communicate()
            if len(clock_topics) != 1 or not contact_topics:
                raise TimeoutError(
                    f"Gazebo clock/contact discovery incomplete: "
                    f"clock={clock_topics} contacts={len(contact_topics)} "
                    f"errors={topic_query_errors[-3:]}"
                )
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    raise RuntimeError(f"simulation launch exited early with {proc.returncode}")
                rclpy.spin_once(observer, timeout_sec=0.10)
                if observer.ready():
                    break
            failures = observer.readiness_failures()
            if failures or not observer.ready():
                partial = {
                    "result": "FAIL",
                    "phase": "no_motion_world_readiness",
                    "scenario_id": scenario_id,
                    "reason": "clock/sensor/TF/watchdog readiness incomplete",
                    "readiness_failures": failures,
                    "observer": observer.summary(),
                    "ros_domain_id_parent": os.environ.get("ROS_DOMAIN_ID"),
                    "ros_graph_counts": {
                        "clock_publishers": observer.count_publishers("/clock"),
                        "scan_publishers": observer.count_publishers("/scan"),
                        "odom_publishers": observer.count_publishers("/odom"),
                        "tf_publishers": observer.count_publishers("/tf"),
                        "watchdog_publishers": observer.count_publishers(
                            "/model/robot_aplus/command_watchdog/status"
                        ),
                    },
                    "launch_pid": proc.pid,
                    "launch_log": str(launch_log),
                }
                output.write_text(json.dumps(partial, indent=2), encoding="utf-8")
                raise TimeoutError("clock/sensor/TF/watchdog readiness incomplete")
            graph = {
                "ros_clock_publishers": observer.count_publishers("/clock"),
                "ros_final_command_publishers": observer.count_publishers("/cmd_vel"),
                "ros_candidate_publishers": observer.count_publishers("/cmd_vel_policy"),
                "ros_final_command_subscribers": observer.count_subscribers("/cmd_vel"),
            }
            if graph["ros_clock_publishers"] != 1:
                raise RuntimeError(f"expected one ROS clock source, got {graph}")
            if graph["ros_final_command_publishers"] != 0 or graph["ros_candidate_publishers"] != 0:
                raise RuntimeError(f"unexpected velocity publisher in no-motion check: {graph}")
            if graph["ros_final_command_subscribers"] != 1:
                raise RuntimeError(f"expected one ROS-to-Gazebo final command bridge, got {graph}")

            final_failures = observer.readiness_failures()
            if final_failures:
                raise RuntimeError(f"readiness became stale before acceptance: {final_failures}")
            watchdog_configuration = None
            if navigation_qualification:
                lifecycle_rows = [
                    json.loads(line) for line in lifecycle_trace.read_text(encoding="utf-8").splitlines()
                    if line.strip()
                ]
                ready_rows = [row for row in lifecycle_rows
                              if row.get("event") == "diagnostic_ready"]
                if len(ready_rows) != 1:
                    raise RuntimeError("watchdog lifecycle configuration event missing or duplicated")
                watchdog_configuration = ready_rows[0]
                if (watchdog_configuration.get("configured") is not True
                        or watchdog_configuration.get("motion_qualification") is not False
                        or watchdog_configuration.get("navigation_qualification") is not True
                        or watchdog_configuration.get("boot_id") != boot_id):
                    raise RuntimeError(
                        "watchdog did not load the expected navigation qualification configuration"
                    )
            result = {
                "result": "PASS",
                "phase": "no_motion_world_readiness",
                "navigation_qualification_requested": navigation_qualification,
                "watchdog_configuration_event": watchdog_configuration,
                "watchdog_trace_path": str(watchdog_trace) if navigation_qualification else None,
                "watchdog_lifecycle_trace_path": (
                    str(lifecycle_trace) if navigation_qualification else None
                ),
                "scenario_id": scenario_id,
                "layout_id": scenario["layout_id"],
                "category": scenario["category"],
                "split": scenario["split"],
                "world_sha256": world_sha,
                "scenario_manifest_sha256": hashlib.sha256(manifest_path.read_bytes()).hexdigest(),
                "ros_domain_id": int(env["ROS_DOMAIN_ID"]),
                "gz_partition": env["GZ_PARTITION"],
                "process_pid": proc.pid,
                "start_pose": scenario["start_pose"],
                "goal_pose_not_used_in_no_motion_check": scenario["goal_pose"],
                "observation_duration_wall_s": time.monotonic() - started_at,
                "sensor_and_watchdog": observer.summary(),
                "ros_graph": graph,
                "gazebo_clock_topics": clock_topics,
                "gazebo_contact_topic_count": len(contact_topics),
                "gazebo_contact_topics": contact_topics,
                "candidate_and_final_velocity_publishers": 0,
                "arm_requested": False,
                "nonzero_command_published": False,
                "launch_log": str(launch_log),
            }
            output.write_text(json.dumps(result, indent=2), encoding="utf-8")
            return result
        finally:
            observer.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            _stop_process_group(proc, cleanup_path)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=Path("ai/configs/navigation_benchmark/scenario_manifest.generated.yaml"))
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timeout-s", type=float, default=30.0)
    parser.add_argument(
        "--navigation-qualification", action="store_true",
        help="enable the explicit bounded watchdog mode for a validation world; still no motion",
    )
    args = parser.parse_args()
    try:
        result = verify(
            args.manifest, args.scenario_id, args.output, args.timeout_s,
            args.navigation_qualification,
        )
    except Exception as exc:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        if not args.output.exists():
            args.output.write_text(json.dumps({
                "result": "FAIL", "phase": "no_motion_world_readiness",
                "scenario_id": args.scenario_id, "reason": repr(exc),
                "launch_log": str(args.output.with_suffix(".launch.log")),
            }, indent=2), encoding="utf-8")
        raise
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
