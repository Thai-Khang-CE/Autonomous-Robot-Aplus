"""Run one isolated Gazebo + NavFn stack per world. Work from workspace root."""

import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from nav2_msgs.msg import Costmap
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from ament_index_python.packages import get_package_share_directory, get_package_prefix

from compare_planners import (
    Probe,
    check_planners,
    collect,
    parameters,
    load_cases,
    stop_launch,
    digest,
    METRICS,
    PATH_FIELDS,
)
from plot_plans import summarize


class CachedProbe(Probe):
    def measure(self, points, allow_unknown=False):
        key = (points.tobytes(), bytes(self.raw.data), allow_unknown)
        if key not in self.cache:
            self.cache[key] = super().measure(points, allow_unknown)
        return self.cache[key]


def run(root, world, domain, source, runs, warmup, jobs):
    name = world["world"]
    folder = root / "inputs" / name.split("_")[0] / name
    out = root / "raw" / source / name
    out.mkdir(parents=True)
    cases = load_cases(folder / "cases.yaml")
    os.environ.update(
        GPL_INPUT=str(folder), ROS_DOMAIN_ID=str(domain), GZ_PARTITION="gpl_" + uuid.uuid4().hex
    )
    rclpy.init(args=[], domain_id=domain)
    node = rclpy.create_node("gpl_benchmark")
    scans, odom, clock, grids = [], [], [], []

    def scan(msg):
        scans.append((time.monotonic(), msg.header.stamp.sec, int(np.isfinite(msg.ranges).sum())))
        if len(scans) == 3:
            np.save(out / "scan.npy", msg.ranges)

    latest = []

    def grid(msg):
        latest[:] = [msg]
        grids.append(digest_grid(msg))

    def digest_grid(msg):
        import hashlib

        return hashlib.sha256(bytes(msg.data)).hexdigest()

    def observe(msg):
        p = msg.pose.pose.position
        odom.append(math.hypot(p.x, p.y))

    node.create_subscription(LaserScan, "/scan", scan, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom", observe, qos_profile_sensor_data)
    node.create_subscription(
        Clock,
        "/clock",
        lambda m: clock.append(m.clock.sec + m.clock.nanosec / 1e9),
        qos_profile_sensor_data,
    )
    node.create_subscription(Costmap, "/global_costmap/costmap_raw", grid, 1)
    process = None
    begin = time.monotonic()
    try:
        while time.monotonic() - begin < 0.65:
            rclpy.spin_once(node, timeout_sec=0.1)
        if any(n != "gpl_benchmark" and not n.startswith("_") for n in node.get_node_names()):
            raise RuntimeError("Occupied domain")
        with (out / "launch.log").open("w") as log:
            process = subprocess.Popen(
                ["ros2", "launch", str(Path(__file__).resolve().with_name("stationary.launch.py"))],
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        probe = CachedProbe(node)
        probe.cache = {}
        params = parameters(node, "/planner_server")
        config = check_planners(params)
        cost = parameters(node, "/global_costmap/global_costmap")
        assert not params["use_sim_time"] and cost["obstacle_layer.enabled"]
        while len(scans) < 5 or not odom or not clock or len(grids) < 2 or not latest:
            if time.monotonic() - begin > 32:
                raise TimeoutError((len(scans), len(odom), len(clock), len(grids)))
            rclpy.spin_once(node, timeout_sec=0.1)
        assert abs(scans[-1][1] - time.time()) < 3 and scans[-1][2] > 0, scans[-1]
        nodes = node.get_node_names()
        assert "controller_server" not in nodes and not node.count_publishers("/cmd_vel")
        snapshot = probe.raw
        meta = snapshot.metadata
        np.save(
            out / "costmap.npy",
            np.asarray(snapshot.data, dtype=np.uint8).reshape(meta.size_y, meta.size_x),
        )
        np.save(
            out / "occupancy.npy",
            np.asarray(probe.grid.data).reshape(probe.grid.info.height, probe.grid.info.width),
        )
        print(name, "ready", len(scans), scans[-1], len(grids), meta.size_x, flush=True)
        start_scan = len(scans)
        start_grid = len(grids) - 1
        start_clock = clock[-1]
        with (out / "metrics.csv").open("w") as f, (out / "paths.csv").open("w") as h:
            metrics = csv.DictWriter(f, fieldnames=METRICS + ["grid_hash"])
            paths = csv.writer(h)
            metrics.writeheader()
            paths.writerow(PATH_FIELDS)
            for case in cases:
                for attempt in range(warmup + runs):
                    phase = "measured" if attempt >= warmup else "warmup"
                    index = attempt - warmup if attempt >= warmup else attempt
                    order = ["Dijkstra", "AStar"]
                    if attempt % 2:
                        order.reverse()
                    for planner in order:
                        if process.poll() is not None:
                            raise RuntimeError("Stack stopped")
                        current = latest[0]
                        row, path = collect(probe, planner, case, config, current)
                        row.update(
                            case=case["name"],
                            run=index,
                            phase=phase,
                            expected="success",
                            grid_hash=digest_grid(current),
                        )
                        metrics.writerow(row)
                        for i, pose in enumerate(path.poses):
                            p, q = pose.pose.position, pose.pose.orientation
                            paths.writerow(
                                [
                                    case["name"],
                                    index,
                                    phase,
                                    planner,
                                    i,
                                    pose.header.frame_id,
                                    p.x,
                                    p.y,
                                    math.atan2(
                                        2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
                                    ),
                                ]
                            )
                f.flush()
        # A short smoke run may finish before the next LiDAR frame.
        deadline = time.monotonic() + 4
        while (
            len(scans) == start_scan or clock[-1] <= start_clock
        ) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert (
            len(scans) > start_scan
            and clock[-1] > start_clock
            and max(odom) < 0.01
            and time.monotonic() - scans[-1][0] < 3
        )
        with (out / "metrics.csv").open() as f:
            stats = summarize(csv.DictReader(f))
        with (out / "summary.csv").open("w") as f:
            writer = csv.DictWriter(f, fieldnames=list(stats[0]))
            writer.writeheader()
            writer.writerows(stats)
        data = dict(
            world,
            state="complete",
            cases=cases,
            runs=runs,
            warmup=warmup,
            jobs=jobs,
            navfn_version=ET.parse(
                Path(get_package_share_directory("nav2_navfn_planner")) / "package.xml"
            ).findtext("version"),
            costmap=dict(
                origin=[meta.origin.position.x, meta.origin.position.y],
                resolution=meta.resolution,
                width=meta.size_x,
                height=meta.size_y,
            ),
            cases_sha256=digest(folder / "cases.yaml"),
            planner_parameters=params,
            costmap_parameters=cost,
            nodes=nodes,
            domain=domain,
            partition=os.environ["GZ_PARTITION"],
            scans=len(scans),
            scans_during_requests=len(scans) - start_scan,
            clock_start=start_clock,
            clock_end=clock[-1],
            odom_samples=len(odom),
            max_odom_distance_m=max(odom),
            grids=grids[start_grid:],
            wall_duration_s=time.monotonic() - begin,
            footprint_radius_m=probe.radius,
        )
        (out / "manifest.tmp").write_text(json.dumps(data, indent=2))
        (out / "manifest.tmp").rename(out / "manifest.json")
        print(
            name,
            "done",
            sum(r["valid_paths"] for r in stats),
            len(set(data["grids"])),
            round(data["wall_duration_s"], 1),
        )
    finally:
        if process is not None:
            # Let ros2 launch signal its own children once before falling back to the group.
            import signal

            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    stop_launch(process)
        node.destroy_node()
        rclpy.try_shutdown()


def save_trace(trace, out, expected):
    dtype = np.dtype(
        [("header", "<i4", 9), ("grid", "u1", (80, 100)), ("visits", "<u4", (80, 100))]
    )
    if trace.stat().st_size != expected * dtype.itemsize:
        raise ValueError(f"Unexpected trace length for {out.name}")
    raw = np.fromfile(trace, dtype=dtype)
    assert np.all(raw["header"][:, 8] == raw["visits"].sum(axis=(1, 2)))
    assert np.all(raw["header"][:, 2:4] == [100, 80])
    assert np.all(raw["header"][:, 0] == 1)
    np.savez_compressed(out / "trace.tmp.npz", **{key: raw[key] for key in dtype.names})
    (out / "trace.tmp.npz").rename(out / "trace.npz")


def worker(root, source, worker_id, jobs, runs, warmup, domain, build):
    counted = source == "expanded_nodes"
    expected = build / "install/nav2_navfn_planner" if counted else Path("/opt/ros/jazzy")
    prefix = Path(get_package_prefix("nav2_navfn_planner")).resolve()
    if prefix != expected.resolve():
        raise RuntimeError(f"Expected NavFn from {expected}, got {prefix}")
    with (root / "worlds.csv").open() as stream:
        worlds = list(csv.DictReader(stream))
    for i, world in enumerate(worlds):
        if i % jobs != worker_id:
            continue
        name = world["world"]
        out = root / "raw" / source / name
        with tempfile.TemporaryDirectory(prefix="gpl_trace_") as scratch:
            trace = Path(scratch) / "counts.bin"
            if counted:
                os.environ["GPL_TRACE"] = str(trace)
            run(root, world, domain + i, source, runs, warmup, jobs)
            if counted:
                count = len(json.loads((out / "manifest.json").read_text())["cases"])
                save_trace(trace, out, count * 2 * (runs + warmup))


if __name__ == "__main__":
    root, source, worker_id, jobs, runs, warmup, domain, build = sys.argv[1:]
    worker(
        Path(root),
        source,
        int(worker_id),
        int(jobs),
        int(runs),
        int(warmup),
        int(domain),
        Path(build),
    )
