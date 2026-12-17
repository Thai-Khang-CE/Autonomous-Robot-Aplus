#!/usr/bin/env python3
"""Run isolated NavFn comparisons from a map and YAML start/goal cases."""
import argparse
from copy import deepcopy
import csv
import fcntl
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.parameter import parameter_value_to_python
import yaml

SHARE = Path(get_package_share_directory('robot_aplus_navigation'))
sys.path.insert(0, str(SHARE / 'tools' / 'global_planner'))
from plan_metrics import Probe, pose, wait
from plot_plans import render_report
from nav2_msgs.action import ComputePathToPose

METRICS = ['case', 'run', 'phase', 'planner', 'expected', 'status', 'error', 'error_name',
           'error_msg', 'outcome_correct', 'poses', 'time_ms', 'latency_ms', 'length_m',
           'start_err_m', 'end_err_m', 'clearance_lb_m', 'circle_ok', 'mean_raw',
           'cost_integral', 'center_ok', 'path_valid', 'validation_error', 'path_hash']
PATH_FIELDS = ['case', 'run', 'phase', 'planner', 'i', 'frame', 'x', 'y', 'yaw']
EXPECTED_FAILURES = {'START_OUTSIDE_MAP', 'GOAL_OUTSIDE_MAP', 'START_OCCUPIED',
                     'GOAL_OCCUPIED', 'NO_VALID_PATH'}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_cases(path):
    spec = yaml.safe_load(path.read_text())
    if not isinstance(spec, dict) or spec.get('frame_id', 'map') != 'map':
        raise ValueError('Cases must use frame_id: map')
    cases = spec.get('cases')
    if not isinstance(cases, list) or not cases:
        raise ValueError('Cases YAML must contain a nonempty cases list')
    names = set()
    for case in cases:
        if not isinstance(case, dict) or not isinstance(case.get('name'), str) or not case['name'].strip():
            raise ValueError('Each case needs a nonempty string name')
        if case['name'] in names:
            raise ValueError(f"Duplicate case name: {case['name']}")
        names.add(case['name'])
        for key in ('start', 'goal'):
            values = case.get(key)
            if not isinstance(values, list) or len(values) not in (2, 3):
                raise ValueError(f"{case['name']}: {key} must be [x, y] or [x, y, yaw]")
            if not all(type(value) in (int, float) and math.isfinite(value) for value in values):
                raise ValueError(f"{case['name']}: {key} must contain finite numbers")
            case[key] = [float(value) for value in values] + ([0.0] if len(values) == 2 else [])
        case.setdefault('expected', 'success')
        if case['expected'] not in ('success', 'failure', 'any'):
            raise ValueError('expected must be success, failure or any')
    return cases


def parameters(node, name):
    listing = node.create_client(ListParameters, name + '/list_parameters')
    if not listing.wait_for_service(timeout_sec=20):
        raise TimeoutError(name)
    names = wait(node, listing.call_async(ListParameters.Request(depth=0))).result.names
    getter = node.create_client(GetParameters, name + '/get_parameters')
    if not getter.wait_for_service(timeout_sec=20):
        raise TimeoutError(name)
    values = wait(node, getter.call_async(GetParameters.Request(names=names))).values
    return {key: parameter_value_to_python(value) for key, value in zip(names, values)}


def check_planners(params):
    configs = []
    for key, astar in [('Dijkstra', False), ('AStar', True)]:
        config = {name[len(key) + 1:]: value for name, value in params.items() if name.startswith(key + '.')}
        if config.get('plugin') != 'nav2_navfn_planner::NavfnPlanner' or config.get('use_astar') != astar:
            raise ValueError(f'{key} must be NavfnPlanner with use_astar={astar}')
        configs.append({name: value for name, value in config.items() if name != 'use_astar'})
    if configs[0] != configs[1]:
        raise ValueError('Dijkstra and AStar must have equivalent parameters except use_astar')
    return configs[0]


def collect(probe, planner, case, config, snapshot):
    request = ComputePathToPose.Goal(planner_id=planner, use_start=True)
    request.start = pose(case['start'][:2])
    request.goal = pose(case['goal'][:2])
    for message, values in [(request.start, case['start']), (request.goal, case['goal'])]:
        message.pose.orientation.z = math.sin(values[2] / 2)
        message.pose.orientation.w = math.cos(values[2] / 2)
    row = dict.fromkeys(METRICS)
    begin = time.perf_counter()
    handle = wait(probe.n, probe.client.send_goal_async(request))
    if not handle.accepted:
        raise RuntimeError('ComputePathToPose request rejected before execution')
    try:
        action = wait(probe.n, handle.get_result_async())
    except TimeoutError:
        wait(probe.n, handle.cancel_goal_async(), timeout=5)
        raise
    row['latency_ms'] = (time.perf_counter() - begin) * 1000
    result = action.result
    row.update(status=action.status, error=result.error_code, error_msg=result.error_msg,
               poses=len(result.path.poses), planner=planner)
    constants = ComputePathToPose.Result
    row['error_name'] = next((name for name in ('NONE', 'UNKNOWN', 'INVALID_PLANNER', 'TF_ERROR',
        'START_OUTSIDE_MAP', 'GOAL_OUTSIDE_MAP', 'START_OCCUPIED', 'GOAL_OCCUPIED', 'TIMEOUT',
        'NO_VALID_PATH') if getattr(constants, name) == result.error_code), 'UNRECOGNIZED')
    succeeded = action.status == 4 and result.error_code == 0 and bool(result.path.poses)
    row.update(path_valid=False, validation_error='')
    points = np.array([(p.pose.position.x, p.pose.position.y) for p in result.path.poses]).reshape(-1, 2)
    if succeeded:
        row['time_ms'] = result.planning_time.sec * 1000 + result.planning_time.nanosec / 1e6
        try:
            assert result.path.header.frame_id == 'map', 'Invalid Path frame'
            assert all(p.header.frame_id == 'map' for p in result.path.poses), 'Invalid pose frame'
            assert np.isfinite(points).all(), 'Nonfinite path coordinates'
            for stamped in result.path.poses:
                p, q = stamped.pose.position, stamped.pose.orientation
                assert all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)), 'Nonfinite pose'
                assert abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1) < 1e-3, 'Invalid orientation quaternion'
            row.update(start_err_m=math.dist(points[0], case['start'][:2]),
                       end_err_m=math.dist(points[-1], case['goal'][:2]))
            assert row['start_err_m'] <= 0.001, 'Start mismatch'
            assert row['end_err_m'] <= config['tolerance'] + 0.001, 'Goal outside tolerance'
            probe.raw = snapshot
            row.update(probe.measure(points, allow_unknown=config['allow_unknown']))
            row['cost_integral'] = row['mean_raw'] * row['length_m']
            row['path_hash'] = hashlib.sha256(np.round(points, 7).tobytes()).hexdigest()
            row['path_valid'] = row['center_ok']
            if not row['path_valid']:
                row['validation_error'] = 'Path center intersects forbidden cells or map boundary'
        except (AssertionError, ValueError, IndexError) as error:
            row['validation_error'] = str(error)
    elif result.path.poses:
        row['validation_error'] = 'Unsuccessful action returned a nonempty path'
    elif action.status == 4 and result.error_code == 0:
        row['validation_error'] = 'Successful action returned an empty path'
    expected = case['expected']
    if expected == 'success':
        correct = succeeded and row['path_valid']
    elif expected == 'failure':
        correct = action.status == 6 and row['error_name'] in EXPECTED_FAILURES and not result.path.poses
    else:
        correct = None
    row['outcome_correct'] = correct
    return row, result.path


def prepare_inputs(args, output):
    map_spec = yaml.safe_load(args.map.read_text())
    if not isinstance(map_spec, dict):
        raise ValueError('Invalid map YAML')
    origin = map_spec.get('origin', [])
    if not isinstance(origin, list) or len(origin) != 3 or not all(
            type(value) in (int, float) and math.isfinite(value) for value in origin):
        raise ValueError('Map origin must contain finite [x, y, yaw]')
    resolution = map_spec.get('resolution')
    if type(resolution) not in (int, float) or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Map resolution must be finite and positive')
    if abs(float(origin[2])) > 1e-9:
        raise ValueError('Nav2 costmaps require an axis-aligned map origin (yaw=0)')
    image = (args.map.parent / map_spec['image']).resolve()
    inputs = output / 'inputs'
    inputs.mkdir()
    import shutil
    image_copy = inputs / ('map' + image.suffix)
    shutil.copyfile(image, image_copy)
    map_spec['image'] = image_copy.name
    (inputs / 'map.yaml').write_text(yaml.safe_dump(map_spec))
    shutil.copyfile(args.cases, inputs / 'cases.yaml')
    shutil.copyfile(args.params_file, inputs / 'params.yaml')
    return dict(map_source=str(args.map), image_source=str(image),
                map_sha256=digest(args.map), image_sha256=digest(image),
                cases_sha256=digest(args.cases), params_sha256=digest(args.params_file))


def stop_launch(process):
    # The process group may outlive its launch parent after an unexpected exit.
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            process.wait(timeout=1)
            return
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                process.wait(timeout=1)
                return
            time.sleep(0.1)
    process.wait(timeout=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--cases', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--params-file', type=Path, default=SHARE / 'config/nav2_params.yaml')
    parser.add_argument('--runs', type=int, default=30)
    parser.add_argument('--warmup', type=int, default=1)
    parser.add_argument('--domain-id', type=int, default=84)
    args = parser.parse_args()
    if args.runs < 1 or args.warmup < 0 or not 0 <= args.domain_id <= 232:
        parser.error('runs>=1, warmup>=0 and domain-id in [0,232] are required')
    for key in ('map', 'cases', 'params_file', 'output'):
        setattr(args, key, getattr(args, key).resolve())
    cases = load_cases(args.cases)
    if args.output.exists() and any(args.output.iterdir()):
        parser.error('Choose a new or empty output directory to keep runs separate')
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = prepare_inputs(args, args.output)
    manifest.update(created_utc=datetime.now(timezone.utc).isoformat(), state='starting',
                    runs=args.runs, warmup=args.warmup, domain_id=args.domain_id, cases=cases,
                    navfn_version=ET.parse(Path(get_package_share_directory('nav2_navfn_planner')) / 'package.xml').findtext('version'))
    process = None
    domain_lock = None
    node = None
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init(args=[], domain_id=args.domain_id)
    node = rclpy.create_node('planner_comparison')
    try:
        domain_lock = (Path(tempfile.gettempdir()) / f'aplus_planner_domain_{args.domain_id}.lock').open('a')
        try:
            fcntl.flock(domain_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError('Another comparison owns this ROS domain; choose --domain-id') from error
        # Detect an already running stack before creating global names in this domain.
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        conflicts = {'planner_server', 'map_server', 'amcl', 'slam_toolbox', 'robot_state_publisher'}
        if conflicts.intersection(name for name, ns in node.get_node_names_and_namespaces()):
            raise RuntimeError('ROS domain is already in use by a robot/Nav2 stack; choose --domain-id')
        with (args.output / 'planner.log').open('w') as log:
            process = subprocess.Popen([
                'ros2', 'launch', 'robot_aplus_navigation', 'global_planning.launch.py',
                'offline_test:=true', 'use_sim_time:=false', 'rviz:=false',
                'map:=' + str(args.output / 'inputs/map.yaml'),
                'params_file:=' + str(args.output / 'inputs/params.yaml')],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe = Probe(node)
            runtime = parameters(node, '/planner_server')
            costmap = parameters(node, '/global_costmap/global_costmap')
            config = check_planners(runtime)
            footprint = yaml.safe_load(costmap['footprint'])
            padding = costmap['footprint_padding']
            probe.radius = max(math.hypot(abs(x) + padding, abs(y) + padding) for x, y in footprint) if footprint else costmap['robot_radius'] + math.sqrt(2) * abs(padding)
            assert costmap['global_frame'] == 'map'
            manifest.update(planner_parameters=runtime, costmap_parameters=costmap,
                            footprint_radius_m=probe.radius, state='running')
            snapshot = deepcopy(probe.raw)
            np.save(args.output / 'costmap.npy', np.array(snapshot.data, dtype=np.uint8).reshape(snapshot.metadata.size_y, snapshot.metadata.size_x))
            np.save(args.output / 'occupancy.npy', np.array(probe.grid.data, dtype=np.int16).reshape(probe.grid.info.height, probe.grid.info.width))
            manifest['costmap'] = dict(resolution=snapshot.metadata.resolution,
                origin=[snapshot.metadata.origin.position.x, snapshot.metadata.origin.position.y],
                width=snapshot.metadata.size_x, height=snapshot.metadata.size_y,
                sha256=hashlib.sha256(bytes(snapshot.data)).hexdigest())
            with (args.output / 'metrics.csv').open('w', newline='') as metrics_file, (args.output / 'paths.csv').open('w', newline='') as paths_file:
                metrics_writer = csv.DictWriter(metrics_file, fieldnames=METRICS)
                paths_writer = csv.DictWriter(paths_file, fieldnames=PATH_FIELDS)
                metrics_writer.writeheader()
                paths_writer.writeheader()
                for case in cases:
                    for attempt in range(args.warmup + args.runs):
                        phase = 'warmup' if attempt < args.warmup else 'measured'
                        run = attempt if phase == 'warmup' else attempt - args.warmup
                        order = ('Dijkstra', 'AStar') if attempt % 2 == 0 else ('AStar', 'Dijkstra')
                        for planner in order:
                            if process.poll() is not None:
                                raise RuntimeError('Planner launch stopped unexpectedly; see planner.log')
                            # All independent measurements use the same initial master grid.
                            probe.raw = snapshot
                            try:
                                row, path = collect(probe, planner, case, config, snapshot)
                            except (RuntimeError, TimeoutError) as error:
                                row = dict.fromkeys(METRICS)
                                row.update(case=case['name'], run=run, phase=phase, planner=planner,
                                           expected=case['expected'], error_name='TRANSPORT_ERROR',
                                           error_msg=str(error), poses=0, outcome_correct=False)
                                metrics_writer.writerow(row)
                                metrics_file.flush()
                                raise
                            row.update(case=case['name'], run=run, phase=phase, expected=case['expected'])
                            metrics_writer.writerow(row)
                            for i, stamped in enumerate(path.poses):
                                p = stamped.pose
                                q = p.orientation
                                yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
                                paths_writer.writerow(dict(case=case['name'], run=run, phase=phase,
                                    planner=planner, i=i, frame=stamped.header.frame_id,
                                    x=p.position.x, y=p.position.y, yaw=yaw))
                            metrics_file.flush()
                            paths_file.flush()
                            print(f"{case['name']} {phase} {run} {planner}: status={row['status']} error={row['error_name']}", flush=True)
            manifest['state'] = 'complete'
    except BaseException as error:
        manifest.update(state='failed', failure=f'{type(error).__name__}: {error}')
        raise
    finally:
        if process is not None:
            stop_launch(process)
        if domain_lock is not None:
            domain_lock.close()
        node.destroy_node()
        rclpy.try_shutdown()
        (args.output / 'manifest.json').write_text(json.dumps(manifest, indent=2, allow_nan=False) + '\n')
    try:
        render_report(args.output, args.output)
    except Exception as error:
        manifest.update(state='report_failed', failure=f'{type(error).__name__}: {error}')
        (args.output / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
        raise
    print(f"Report: {args.output / 'report.html'}")


if __name__ == '__main__':
    main()
