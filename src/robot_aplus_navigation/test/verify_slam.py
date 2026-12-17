#!/usr/bin/env python3
"""Verify a running Gazebo SLAM session and save its occupancy map and pose graph."""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import SaveMap
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import SerializePoseGraph
from tf2_ros import Buffer, TransformListener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--timeout', type=float, default=60.0)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=[])
    node = Node('verify_slam', parameter_overrides=[rclpy.Parameter('use_sim_time', value=True)])
    transforms = Buffer()
    _listener = TransformListener(transforms, node)  # Keep the subscriptions alive.
    latest = {}
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', lambda m: latest.update(map=m), map_qos)
    node.create_subscription(LaserScan, '/scan', lambda m: latest.update(scan=m), qos_profile_sensor_data)
    node.create_subscription(Clock, '/clock', lambda m: latest.update(clock=m), 10)

    def wait(predicate, label):
        deadline = time.monotonic() + args.timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(label)
            rclpy.spin_once(node, timeout_sec=0.1)

    def call(client, request):
        if not client.wait_for_service(timeout_sec=args.timeout):
            raise TimeoutError(client.srv_name)
        future = client.call_async(request)
        wait(future.done, client.srv_name)
        return future.result()

    try:
        for name in ('slam_toolbox', 'map_saver'):
            client = node.create_client(GetState, f'/{name}/get_state')
            wait(lambda: call(client, GetState.Request()).current_state.id == 3, f'{name} active')
        wait(lambda: all(key in latest for key in ('map', 'scan', 'clock')), 'map, scan and clock')
        # Initial scans may predate the first map->odom TF after startup/resume.
        wait(lambda: transforms.can_transform(
            'map', latest['scan'].header.frame_id,
            Time.from_msg(latest['scan'].header.stamp)), 'TF at scan timestamp')
        scan = latest['scan']
        wait(lambda: {'slam_toolbox', 'map_saver'}.issubset(
            {name for name, namespace in node.get_node_names_and_namespaces()}), 'SLAM graph discovery')
        names = [name for name, namespace in node.get_node_names_and_namespaces()]
        assert names.count('slam_toolbox') == 1, names
        assert 'amcl' not in names and 'map_server' not in names, names
        grid = latest['map']
        assert grid.header.frame_id == 'map'
        assert grid.info.width > 0 and grid.info.height > 0 and grid.info.resolution > 0
        assert len(grid.data) == grid.info.width * grid.info.height
        assert all(-1 <= value <= 100 for value in grid.data)
        assert 0 in grid.data and 100 in grid.data
        clock = latest['clock'].clock
        scan_age = clock.sec + clock.nanosec * 1e-9 - scan.header.stamp.sec - scan.header.stamp.nanosec * 1e-9
        assert math.isfinite(scan_age) and -0.1 <= scan_age <= 1.0, scan_age
        saver = node.create_client(SaveMap, '/map_saver/save_map')
        saved = call(saver, SaveMap.Request(
            map_topic='map', map_url=str(args.output.resolve() / 'slam_map'),
            image_format='pgm', map_mode='trinary', free_thresh=0.25, occupied_thresh=0.65))
        assert saved.result, saved
        serializer = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        serialized = call(serializer, SerializePoseGraph.Request(
            filename=str(args.output.resolve() / 'slam_graph')))
        assert serialized.result == 0, serialized
        for filename in ('slam_map.yaml', 'slam_map.pgm', 'slam_graph.posegraph', 'slam_graph.data'):
            assert (args.output / filename).stat().st_size > 0, filename
        report = dict(map_size=[grid.info.width, grid.info.height], resolution_m=grid.info.resolution,
                      scan_age_s=scan_age, tf_at_scan=True, map_saved=True, graph_saved=True,
                      free_cells=list(grid.data).count(0), occupied_cells=list(grid.data).count(100))
        (args.output / 'verification.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
