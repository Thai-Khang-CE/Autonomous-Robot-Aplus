#!/usr/bin/env python3
"""Measure an isolated, stationary Gazebo planning run. Only changes one static test box."""
import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path
import numpy as np
import rclpy
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformListener
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import PoseWithCovarianceStamped
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from google.protobuf import text_format
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'global_planner'))
from plan_metrics import Probe, save_rows


def yaw_of(q):
    """Sign-invariant yaw extraction in [-pi, pi] for both q and -q."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    """Shortest signed angular difference a - b wrapped to [-pi, pi]."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def gz_service(endpoint, req, msg):
    output = subprocess.check_output(
        ['gz', 'service', '-s', '/world/aplus/' + endpoint, '--reqtype', req,
         '--reptype', 'gz.msgs.Boolean', '--timeout', '4000',
         '--req', text_format.MessageToString(msg)],
        text=True, timeout=10)
    assert 'data: true' in output, output


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out',type=Path)
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    if not os.getenv('GZ_PARTITION') or os.getenv('ROS_DOMAIN_ID','0')=='0':
        raise RuntimeError('Use a dedicated domain and Gazebo partition')
    rclpy.init()
    n = rclpy.create_node('stationary_probe')
    try:
        tfs = Buffer()
        TransformListener(tfs, n)
        latest = {}
        odom = []
        truth = []
        commands = []
        edges_seen = set()
        gz_lock = threading.Lock()
        gz = GzNode()

        def model(msg):
            for p in msg.pose:
                if p.name == 'robot_aplus':
                    sample = (p.position.x, p.position.y, yaw_of(p.orientation))
                    with gz_lock:
                        truth.append(sample)

        def on_cmd(msg):
            with gz_lock:
                commands.append(str(msg))

        gz.subscribe(Pose_V, '/model/robot_aplus/pose', model)
        gz.subscribe(Twist, '/model/robot_aplus/cmd_vel', on_cmd)
        latch = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for typ, topic, qos in [(LaserScan, '/scan', qos_profile_sensor_data), (Clock, '/clock', 10),
                                (String, '/robot_description', latch),
                                (PoseWithCovarianceStamped, '/amcl_pose', latch)]:
            n.create_subscription(typ, topic, (lambda t: lambda m: latest.update({t: m}))(topic), qos)
        n.create_subscription(
            Odometry, '/odom',
            lambda m: odom.append((m.pose.pose.position.x, m.pose.pose.position.y,
                                   m.twist.twist.linear.x, m.twist.twist.angular.z)), 10)

        def track(msg):
            for t in msg.transforms:
                edge = t.header.frame_id + ' -> ' + t.child_frame_id
                edges_seen.add(edge)

        n.create_subscription(TFMessage, '/tf', track, 50)
        n.create_subscription(TFMessage, '/tf_static', track, latch)
        probe = Probe(n)

        def snapshot_truth():
            with gz_lock:
                return list(truth)

        def snapshot_commands():
            with gz_lock:
                return list(commands)

        def until(fn, seconds=20):
            deadline = time.monotonic() + seconds
            while not fn():
                if time.monotonic() > deadline:
                    raise TimeoutError(str(fn))
                rclpy.spin_once(n, timeout_sec=.1)

        until(lambda: len(latest) == 4 and odom and snapshot_truth()
              and tfs.can_transform('map', 'lidar_link', Time()))
        get = lambda target, source: tfs.lookup_transform(target, source, Time())
        base = get('map', 'base_link').transform
        start = (base.translation.x, base.translation.y)
        truth_now = snapshot_truth()[-1]
        assert math.dist(start, truth_now[:2]) < .12
        assert abs(angle_diff(yaw_of(base.rotation), truth_now[2])) < .12
        edges = ['map -> odom', 'odom -> base_footprint', 'base_footprint -> base_link',
                 'base_link -> lidar_link']
        assert set(edges) <= edges_seen, edges_seen
        assert not n.count_publishers('/cmd_vel') and not n.count_subscribers('/cmd_vel')
        cmd_info = subprocess.check_output(
            ['gz', 'topic', '-i', '-t', '/model/robot_aplus/cmd_vel'], text=True, timeout=10)
        assert 'No publishers' in cmd_info, cmd_info
        goal = (0., 2.)

        def cell(x, y):
            m = probe.raw.metadata
            return probe.raw.data[int((y - m.origin.position.y) / m.resolution) * m.size_x
                                  + int((x - m.origin.position.x) / m.resolution)]

        def front():
            scan = latest['/scan']
            i = round((math.pi / 2 - scan.angle_min) / scan.angle_increment)
            return min(scan.ranges[i - 1:i + 2])

        def face():
            return max(cell(x, y) for x in [-.075, -.025, .025, .075] for y in [.925, .975, 1.025])

        rows = []
        paths = []
        checks = {}

        def sample(stage):
            checks[stage] = {'scan_m': front(), 'box_face_max_raw': face(), 'near_raw': cell(.325, .975)}
            np.save(args.out / (stage + '-raw.npy'), np.array(probe.raw.data, dtype=np.uint8).reshape(
                probe.raw.metadata.size_y, probe.raw.metadata.size_x))
            for key in ('Dijkstra', 'AStar'):
                row, xy = probe.request(key, start, goal, actual=True)
                rows.append(dict(case=stage, run=0, **row))
                assert row['center_ok'] and row['circle_ok'], row
                paths.extend(dict(case=stage, planner=key, i=i, x=x, y=y) for i, (x, y) in enumerate(xy))
                inside = (np.abs(xy[:, 0]) < .20) & (np.abs(xy[:, 1] - 1.15) < .20)
                assert bool(inside.any()) == (stage != 'inserted')

        sample('before')
        assert front() > 1.6 and face() != 254
        name = 'planning_probe_' + uuid.uuid4().hex[:10]
        shape = '<geometry><box><size>0.4 0.4 0.4</size></box></geometry>'
        sdf = (f"<sdf version='1.9'><model name='{name}'><static>true</static><pose>0 1.15 .2 0 0 0</pose>"
               f"<link name='box'><collision name='collision'>{shape}</collision>"
               f"<visual name='visual'>{shape}</visual></link></model></sdf>")
        created = False
        try:
            gz_service('create', 'gz.msgs.EntityFactory', EntityFactory(sdf=sdf))
            created = True
            until(lambda: .85 < front() < 1.05 and face() == 254 and 0 < cell(.325, .975) < 254)
            sample('inserted')
        finally:
            if created:
                try:
                    gz_service('remove', 'gz.msgs.Entity', Entity(name=name, type=Entity.MODEL))
                except Exception as exc:
                    print(f'Warning: failed to remove temporary obstacle {name}: {exc}',
                          file=sys.stderr, flush=True)
        until(lambda: front() > 1.6 and face() < 253)
        sample('cleared')
        save_rows(args.out / 'stationary-metrics.csv', rows)
        save_rows(args.out / 'stationary-paths.csv', paths)
        clock = latest['/clock'].clock
        def stamp(t): return t.sec + t.nanosec * 1e-9
        stamp_scan = latest['/scan'].header.stamp
        until(lambda: tfs.can_transform('map', 'lidar_link', Time.from_msg(stamp_scan)))
        at_scan = tfs.lookup_transform('map', 'lidar_link', Time.from_msg(stamp_scan))
        truth_snap = snapshot_truth()
        commands_snap = snapshot_commands()
        truth_arr = np.array(truth_snap, dtype=float)
        yaw_deltas = np.array([angle_diff(y, truth_snap[0][2]) for _, _, y in truth_snap])
        max_world_delta = [float(np.ptp(truth_arr[:, 0])), float(np.ptp(truth_arr[:, 1])),
                           float(np.ptp(yaw_deltas))]
        data = {'checks': checks, 'tf_edges': sorted(edges_seen),
                'localized_start': start, 'clock_s': stamp(clock), 'scan_s': stamp(stamp_scan),
                'tf_at_scan_s': stamp(at_scan.header.stamp),
                'amcl_cov_xy': [latest['/amcl_pose'].pose.covariance[i] for i in (0, 7)],
                'gazebo_pose_samples': len(truth_snap), 'world_start_xy_yaw': truth_snap[0],
                'world_end_xy_yaw': truth_snap[-1], 'max_world_delta_xy_yaw': max_world_delta,
                'odom_samples': len(odom), 'max_abs_odom_xy_v_w': np.abs(odom).max(axis=0).tolist(),
                'actuator_messages': len(commands_snap),
                'raw_classes': dict(zip(*[v.tolist() for v in np.unique(probe.raw.data, return_counts=True)]))}
        (args.out / 'stationary.json').write_text(json.dumps(data, indent=2))
        print(json.dumps(data, indent=2), flush=True)
        assert max(max_world_delta) < .001 and np.abs(odom).max() < .001 and not commands_snap
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
