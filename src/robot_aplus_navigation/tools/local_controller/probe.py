"""Measure one AStar/FollowPath trial. Run in an isolated ROS and Gazebo domain."""
import atexit
from collections import Counter
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Path as RosPath, Odometry
import numpy as np
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
import yaml

from lifecycle import MANAGERS, manager, shutdown
from metrics import verify_goal_checker

out = Path(sys.argv[1])
root = Path(os.environ['LPC_ROOT'])
trial = json.loads((out / 'trial.json').read_text())
mode = trial['mode']
origin, goal = trial['start'], trial['goal']
ref = root / 'paths' / (trial['route'] + '.json')
clock = []
truth = []
amcl = []
pairs = Counter()
hits = []
lock = threading.Lock()
commands = []
scans = []
odom = []
states = []
usage = []
rclpy.init()
n = rclpy.create_node('controller_comparison')
managers = {kind: manager(n, kind) for kind in MANAGERS}
buf = Buffer()
listener = TransformListener(buf, n)


def stamp(t):
    return t.sec + t.nanosec * 1e-9


def now():
    return clock[-1] if clock else 0.


def observe():
    for line in observer.stdout:
        pose, batch, reports = json.loads(line)
        with lock:
            for a, b, count in batch:
                pairs[a, b] += count
            hits.extend((t or pose[0], pair) for t, pair in reports)
            truth.append(pose)


def close_observer():
    observer.stdin.close()
    try:
        observer.wait(timeout=4)
    except subprocess.TimeoutExpired:
        observer.terminate()
        observer.wait(timeout=3)
    observer_thread.join(timeout=2)
    (out / 'observer_exit.txt').write_text(str(observer.returncode))


def wait(cond, secs, name='response'):
    end = time.monotonic() + secs
    while not cond():
        if time.monotonic() > end:
            raise TimeoutError(name)
        rclpy.spin_once(n, timeout_sec=.1)


def result(f, t):
    wait(f.done, t)
    return f.result()


def parameters(server, keys):
    client = n.create_client(GetParameters, f'/{server}/get_parameters')
    assert client.wait_for_service(timeout_sec=6)
    values = result(client.call_async(GetParameters.Request(names=keys)), 6).values
    return {k: {1: v.bool_value, 2: v.integer_value, 3: v.double_value,
                4: v.string_value, 9: list(v.string_array_value)}.get(v.type)
            for k, v in zip(keys, values)}


def path():
    if not ref.exists():
        planner = ActionClient(n, ComputePathToPose, '/compute_path_to_pose')
        assert planner.wait_for_server(timeout_sec=10)
        query = ComputePathToPose.Goal(use_start=True, planner_id='AStar')
        for p, xy in [(query.start, origin), (query.goal, goal)]:
            p.header.frame_id = 'map'
            p.pose.position.x, p.pose.position.y = xy
            p.pose.orientation.w = 1.
        h = result(planner.send_goal_async(query), 8)
        response = result(h.get_result_async(), 15)
        assert response.status == 4, response.result.error_code
        vertices = [[p.pose.position.x, p.pose.position.y,
                     p.pose.orientation.z, p.pose.orientation.w]
                    for p in response.result.path.poses]
        assert len(vertices) > 1
        assert math.dist(vertices[0][:2], origin) < .001
        assert math.dist(vertices[-1][:2], goal) < .001
        tmp = out / 'path.json'
        tmp.write_text(json.dumps(vertices, allow_nan=False))
        os.link(tmp, ref)
    vertices = json.loads(ref.read_text())
    msg = RosPath()
    msg.header.frame_id = 'map'
    for x, y, z, w in vertices:
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = z, w
        msg.poses.append(p)
    length = np.linalg.norm(np.diff(np.array(vertices)[:, :2], axis=0), axis=1).sum()
    return msg, float(length)


def resources():
    fields = proc.read_text().split()
    usage.append((time.monotonic(), (int(fields[13]) + int(fields[14])) /
                  os.sysconf('SC_CLK_TCK'), int(fields[23])*os.sysconf('SC_PAGE_SIZE')/2**20))


def save(name, header, rows):
    with (out / name).open('w') as f:
        f.write(header + '\n')
        csv.writer(f).writerows(rows)


observer = subprocess.Popen([sys.executable, Path(__file__).with_name('telemetry.py')],
                            env=dict(os.environ, GZ_TRANSPORT_RCVHWM='30000'),
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
atexit.register(close_observer)
observer_thread = threading.Thread(target=observe, daemon=True)
observer_thread.start()
n.create_subscription(Clock, '/clock', lambda m: clock.append(stamp(m.clock)), 10)
n.create_subscription(LaserScan, '/scan', lambda m: scans.append(stamp(m.header.stamp)),
                      qos_profile_sensor_data)
n.create_subscription(Odometry, '/odom', lambda m: odom.append(stamp(m.header.stamp)), 10)
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', amcl.append,
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
for topic in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel'):
    n.create_subscription(Twist, '/' + topic, lambda m, key=topic: commands.append(
        (now(), time.monotonic(), key, m.linear.x, m.angular.z)), 20)
n.create_subscription(CollisionMonitorState, '/collision_monitor_state',
                      lambda m: states.append((now(), m.action_type, m.polygon_name)), 20)
for server in ('collision_monitor', 'controller_server', 'planner_server', 'bt_navigator'):
    client = n.create_client(GetState, f'/{server}/get_state')
    assert client.wait_for_service(timeout_sec=30), server
    deadline = time.monotonic() + 35
    while time.monotonic() < deadline:
        future = client.call_async(GetState.Request())
        try:
            if result(future, 2).current_state.id == 3:
                break
        except TimeoutError:
            future.cancel()
        time.sleep(.2)
    else:
        raise TimeoutError(server)
profile = parameters('controller_server', ['FollowPath.plugin', 'controller_plugins',
                     'general_goal_checker.xy_goal_tolerance',
                     'general_goal_checker.yaw_goal_tolerance', 'controller_frequency'])
verify_goal_checker(root, profile)
if mode == 'dwb':
    profile.update(parameters('controller_server', [
        'FollowPath.xy_goal_tolerance', 'FollowPath.vx_samples', 'FollowPath.vtheta_samples',
        'FollowPath.min_speed_theta', 'FollowPath.angular_granularity']))
    assert profile['FollowPath.xy_goal_tolerance'] == profile['general_goal_checker.xy_goal_tolerance']
cfg = yaml.safe_load((root/'config/controllers'/(mode+'.yaml')).read_text())
critical = {'dwb': ('trajectory_generator_name', 'sim_period', 'PathAlign.scale',
                    'PathDist.scale', 'GoalDist.scale', 'Oscillation.oscillation_reset_angle',
                    'short_circuit_trajectory_evaluation', 'publish_evaluation'),
            'rpp': ('rotate_to_heading_angular_vel', 'stateful', 'max_angular_accel'),
            'mppi': ('time_steps', 'batch_size', 'model_dt')}
expected_params = {'FollowPath.'+k: cfg[k] for k in critical[mode] if k in cfg}
if expected_params:
    actual = parameters('controller_server', list(expected_params))
    assert actual == expected_params, (actual, expected_params)
    profile.update(actual)
profile.update(parameters('planner_server', ['AStar.plugin', 'AStar.use_astar']))
(out / 'profile.json').write_text(json.dumps(profile, indent=2))
assert profile['AStar.use_astar'] is True and profile['controller_plugins'] == ['FollowPath']
assert profile['FollowPath.plugin'] == yaml.safe_load(
    (root / 'config/controllers' / (mode + '.yaml')).read_text())['plugin']
assert profile['controller_frequency'] == 20.
topics = subprocess.check_output(['gz', 'topic', '-l'], text=True, timeout=10).splitlines()
assert all(f'/bench/contact_{i:02}' in topics for i in range(11))
wait(lambda: truth and amcl and clock and odom and scans and pairs, 15, 'sensors')
wait(lambda: buf.can_transform('map', 'base_footprint', Time()), 5, 'tf')
wait(lambda: len(scans) >= 5, 8, 'scan')
wait(lambda: max(abs(now()-t) for t in (truth[-1][0], scans[-1], odom[-1])) < .2,
     8, 'fresh sensors after Gazebo discovery')
print('ready', now(), truth[-1], origin, flush=True)
assert math.dist(truth[-1][1:3], origin) < .01 and not hits
assert 0 < truth[-1][0] and abs(now()-truth[-1][0]) < .5
assert abs(now()-scans[-1]) < .5 and abs(now()-odom[-1]) < .5
tf = buf.lookup_transform('map', 'base_footprint', Time()).transform.translation
assert math.dist([tf.x, tf.y], origin) < .25, tf
ref_path, length = path()
timeout = max(30., 3*length/.25+10)
ac = ActionClient(n, FollowPath, '/follow_path')
assert ac.wait_for_server(timeout_sec=10)
pid = re.search(r'controller_server-\d+\]: process started with pid \[(\d+)\]',
                (out / 'nav.log').read_text()).group(1)
proc = Path('/proc') / pid / 'stat'
sampler = n.create_timer(.5, resources)
resources()
# A latest-available TF can predate the robot pose after planning. AMCL
# publishes map -> odom into the future, so require coverage at dispatch.
wait(lambda: buf.can_transform('map', 'odom', Time(nanoseconds=round(now()*1e9))) and
     max(abs(now()-t) for t in (truth[-1][0], scans[-1], odom[-1])) < .2,
     8, 'fresh map -> odom and sensors before FollowPath')
assert not hits and math.dist(truth[-1][1:3], origin) < .01
sim = now()
start = time.monotonic()
i = len(truth)-1
with lock:
    pairs.clear()
    hits.clear()
g = FollowPath.Goal(path=ref_path, controller_id='FollowPath',
                    goal_checker_id='general_goal_checker', progress_checker_id='progress_checker')
(out / 'sent').touch()
h = result(ac.send_goal_async(g), 10)
assert h.accepted
future = h.get_result_async()
wait(lambda: future.done() or now()-sim >= timeout or hits, 6*timeout+30, 'action')
timed_out = not future.done() and not hits
if not future.done():
    result(h.cancel_goal_async(), 8)
res = result(future, 10)
elapsed = now()-sim
wall = time.monotonic()-start
resources()
# Gazebo transport and ROS executors may deliver the same simulation
# instant at different wall times, especially under CPU load.
cut = sim+elapsed
(out / 'action.json').write_text(json.dumps(dict(status=res.status, error=res.result.error_code,
                                                elapsed=elapsed, sim_start=sim, wall=wall)))
wait(lambda: truth[-1][0] >= cut+1 and now() >= cut+1, 30, 'settling')
stamps = [row[0] for row in truth]
i = max(0, int(np.searchsorted(stamps, sim, side='right'))-1)
j = int(np.searchsorted(stamps, cut, side='right'))
k = int(np.searchsorted(stamps, cut+1))+1
with lock:
    final_pairs = dict(pairs)
    final_hits = [h for h in hits if h[0] <= stamps[k-1]]
samples = truth[i:k]
save('amcl.csv', 'sim_s,x_m,y_m,yaw_rad', (
    (stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
     2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)) for m in amcl))
save('poses.csv', 'sim_s,x_m,y_m,yaw_rad', samples)
save('commands.csv', 'sim_s,wall_s,topic,v,w', commands)
save('states.csv', 'sim_s,action,polygon', states)
save('resources.csv', 'wall_s,cpu_s,rss_mb', usage)
(out / 'contacts.json').write_text(json.dumps(
    {'pairs': [[*k, v] for k, v in final_pairs.items()], 'hits': final_hits}))
assert any('floor_collision' in name for pair in final_pairs for name in pair)
assert len(samples) >= 5 and abs(samples[-1][0]-(cut+1)) < .3
end = samples[-1]
settled = math.dist(end[1:3], samples[-5][1:3]) < .005 and abs(
    math.remainder(end[3]-samples[-5][3], 2*math.pi)) < .01
xy, yaw = math.dist(end[1:3], goal), abs(end[3])
outcome = ('collision' if final_hits else 'timeout' if timed_out else
           'stuck' if res.result.error_code == 105 else
           'aborted' if res.status != 4 or res.result.error_code else
           'unsettled' if not settled else 'pose_error' if xy > .15 or yaw > .15 else 'success')
data = dict(**trial, sim_start=sim, elapsed=elapsed, wall=wall, timeout=timeout,
            status=res.status, error=res.result.error_code, outcome=outcome,
            goal_m=xy, yaw_rad=yaw, settled=settled, samples=j-i, contacts=len(final_hits),
            length_ref=length, path_sha256=hashlib.sha256(ref.read_bytes()).hexdigest())
tmp = out / 'result.tmp'
tmp.write_text(json.dumps(data, indent=2, allow_nan=False))
tmp.replace(out / 'result.json')
print(json.dumps(data), flush=True)
sampler.cancel()
close_observer()
atexit.unregister(close_observer)
shutdown(managers, result, out)
n.destroy_node()
rclpy.try_shutdown()
