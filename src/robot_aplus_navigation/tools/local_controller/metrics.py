"""Offline measurements using Gazebo simulation stamps and the unpadded footprint."""
import csv
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml


def rms(x):
    return float(np.sqrt(np.mean(x*x)))


def distances(points, path):
    """Nearest nondegenerate line segment, returning distance and tangent angle."""
    seg = np.diff(path, axis=0)
    keep = np.linalg.norm(seg, axis=1) > 1e-9
    delta = points[:, None, :] - path[:-1][keep]
    seg = seg[keep]
    u = np.clip((delta*seg).sum(axis=2) / (seg*seg).sum(axis=1), 0, 1)
    d = np.linalg.norm(delta-u[:, :, None]*seg, axis=2)
    k = d.argmin(axis=1)
    return d[np.arange(len(d)), k], np.arctan2(seg[k, 1], seg[k, 0])


@lru_cache(maxsize=32)
def geometry(root, world):
    cfg = yaml.safe_load((root / 'config/nav2_params.yaml').read_text())
    costmap = cfg['local_costmap']['local_costmap']['ros__parameters']
    footprint = np.array(json.loads(costmap['footprint']))
    return footprint, collision_boxes(root / 'inputs' / world / (world+'.sdf'))


def collision_boxes(path):
    """Read the static, axis-aligned boxes shared by map creation and clearance."""
    boxes = []
    sdf = ET.parse(path)
    for m in sdf.iter('model'):
        if m.get('name') == 'floor':
            continue
        pose = list(map(float, m.findtext('pose').split()))
        if (pose[3:] != [0., 0., 0.] or m.findtext('static') != 'true' or
                m.find('link/pose') is not None or m.find('link/collision/pose') is not None
                or m.find('link/collision') is None):
            raise ValueError(f"Unsupported collision geometry in {path}: {m.get('name')}")
        for c in m.findall('link/collision'):
            size = list(map(float, c.findtext('geometry/box/size').split()))
            boxes.append((pose[:2], np.array(size[:2])/2))
    return boxes


def clearance(poses, footprint, boxes):
    """Distance from rotating convex footprint to each axis-aligned box.

    Test separating axes first. For disjoint polygons the closest feature
    pair always contains at least one vertex.
    """
    yaw = poses[:, 2]
    c, s = np.cos(yaw), np.sin(yaw)
    rot = np.array([[c, -s], [s, c]]).transpose(2, 0, 1)
    vertices = footprint @ rot.transpose(0, 2, 1) + poses[:, None, :2]
    edges = np.roll(vertices, -1, axis=1) - vertices
    normals = edges[:, :, ::-1] * [1, -1]
    answer = np.full(len(yaw), np.inf)
    for center, half in boxes:
        v = vertices-center
        corners = np.array([[1, 1], [-1, 1], [1, -1], [-1, -1]])*half
        outside = np.any((v.min(axis=1) > half) | (v.max(axis=1) < -half), axis=1)
        # Footprint must be counterclockwise, so outward normals point right.
        outside |= np.any((-v*normals).sum(axis=2) > (np.abs(normals)*half).sum(axis=2), axis=1)
        d1 = np.linalg.norm(np.maximum(0, np.abs(v)-half), axis=2).min(axis=1)
        delta = corners[None, :, None, :] - v[:, None, :, :]
        e = edges[:, None, :, :]
        u = np.clip((delta*e).sum(axis=3)/(e*e).sum(axis=3), 0, 1)
        d2 = np.linalg.norm(delta-u[..., None]*e, axis=3).min(axis=(1, 2))
        answer = np.minimum(answer, np.where(outside, np.minimum(d1, d2), 0.))
    return answer


def motion(v, w, dt, prefix):
    a = np.diff(v)/dt
    alpha = np.diff(w)/dt
    signs = np.sign(w[np.abs(w) > .05])
    return {prefix+k: val for k, val in {
        'a_rms': rms(a), 'alpha_rms': rms(alpha), 'jerk_rms': rms(np.diff(a)/dt),
        'angular_jerk_rms': rms(np.diff(alpha)/dt), 'w_tv': np.abs(np.diff(w)).sum(),
        'turn_reversals': np.count_nonzero(np.diff(signs))}.items()}


@lru_cache(maxsize=8)
def goal_checker(root):
    config = yaml.safe_load((root / 'config/nav2_params.yaml').read_text())
    return config['controller_server']['ros__parameters']['general_goal_checker']


def verify_goal_checker(root, profile):
    checker = goal_checker(root)
    for key in ('xy_goal_tolerance', 'yaw_goal_tolerance'):
        if profile['general_goal_checker.' + key] != checker[key]:
            raise ValueError(f'Unexpected runtime goal tolerance: {key}')


def amcl_error(samples, estimates):
    """Compare only overlapping scan stamps with interpolated Gazebo XY."""
    t = estimates[:, 0]
    valid = (t >= samples[0, 0]) & (t <= samples[-1, 0])
    if not np.any(valid):
        return None
    truth = np.column_stack([np.interp(t[valid], samples[:, 0], v) for v in samples[:, 1:3].T])
    return 100 * rms(np.linalg.norm(estimates[valid, 1:3] - truth, axis=1))


def amcl_yaw_error(samples, estimates):
    """Compare yaw at matching scan stamps, including wraps across +/- pi."""
    if estimates.shape[1] < 4:
        return None
    t = estimates[:, 0]
    valid = (t >= samples[0, 0]) & (t <= samples[-1, 0])
    if not valid.any():
        return None
    truth = np.interp(t[valid], samples[:, 0], np.unwrap(samples[:, 3]))
    return math.degrees(rms(np.angle(np.exp(1j*(estimates[valid, 3] - truth)))))


def metrics(root, folder):
    data = json.loads((folder / 'result.json').read_text())
    profile = json.loads((folder / 'profile.json').read_text())
    assert profile['AStar.use_astar'] is True
    verify_goal_checker(root, profile)
    assert profile['FollowPath.plugin'] == yaml.safe_load(
        (root / 'config/controllers' / (data['mode']+'.yaml')).read_text())['plugin']
    ref = (root / 'paths' / (data['route']+'.json')).read_bytes()
    assert hashlib.sha256(ref).hexdigest() == data['path_sha256']
    path = np.array(json.loads(ref))[:, :2]
    assert math.dist(path[0], data['start']) < .001 and math.dist(path[-1], data['goal']) < .001
    samples = np.loadtxt(folder / 'poses.csv', delimiter=',', skiprows=1)
    assert math.dist(samples[0, 1:3], data['start']) < .01
    assert abs(math.dist(samples[-1, 1:3], data['goal'])-data['goal_m']) < 1e-6
    assert np.all(np.diff(samples[:, 0]) > 0)
    assert len(samples) >= data['samples']+5
    assert data['contacts'] == len(json.loads((folder / 'contacts.json').read_text())['hits'])
    # Archived runs may predate logging of /amcl_pose.
    if (folder / 'amcl.csv').is_file():
        estimates = np.loadtxt(folder / 'amcl.csv', delimiter=',', skiprows=1, ndmin=2)
        data['amcl_rmse_cm'] = amcl_error(samples, estimates)
        data['amcl_yaw_rmse_deg'] = amcl_yaw_error(samples, estimates)
    track = samples[:data['samples']]
    xy = track[:, 1:3]
    err, tangent = distances(xy, path)
    heading = np.angle(np.exp(1j*(tangent-track[:, 3])))
    ds = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    length = ds.sum()
    gap = clearance(samples[:, 1:], *geometry(root, data['world']))
    dt = .05
    times = np.arange(track[0, 0], max(track[-1, 0], track[0, 0]+4*dt), dt)
    theta = np.interp(times, track[:, 0], np.unwrap(track[:, 3]))
    dx, dy = [np.diff(np.interp(times, track[:, 0], u)) for u in xy.T]
    mid = (theta[1:]+theta[:-1])/2
    v = (dx*np.cos(mid)+dy*np.sin(mid))/dt
    w = np.diff(theta)/dt
    stopped = (np.abs(v) < .01) & (np.abs(w) < .05)
    usage = np.loadtxt(folder / 'resources.csv', delimiter=',', skiprows=1)
    with (folder / 'commands.csv').open() as f:
        commands = list(csv.DictReader(f))
    with (folder / 'states.csv').open() as f:
        actions = [int(r['action']) for r in csv.DictReader(f) if
                   data['sim_start'] <= float(r['sim_s']) <= data['sim_start']+data['elapsed']]
    warnings = (folder / 'nav.log').read_text(errors='replace').count('Control loop missed')
    data.update(
        family=data['world'].split('_')[0], goal_cm=data['goal_m']*100,
        yaw_deg=math.degrees(data['yaw_rad']), rmse_cm=rms(err)*100,
        mean_cm=err.mean()*100, peak_cm=err.max()*100, p95_cm=np.percentile(err, 95)*100,
        heading_rmse_deg=math.degrees(rms(heading)),
        ds_rmse_cm=100*math.sqrt(np.dot(ds, (err[:-1]**2+err[1:]**2)/2)/length)
        if length > 1e-5 else None,
        length_m=length, length_ratio=length/data['length_ref'],
        avg_mps=length/max(data['elapsed'], 1e-9), stop_s=dt*stopped.sum(),
        stops=np.count_nonzero(stopped[1:] & ~stopped[:-1]),
        gap_min_cm=gap.min()*100, gap_p05_cm=np.percentile(gap, 5)*100,
        gap_mean_cm=gap.mean()*100, near=int(gap.min() < .05),
        interventions=sum(x != 0 and x != prev for prev, x in zip([0]+actions, actions)),
        cpu_pct=100*(usage[-1, 1]-usage[0, 1])/(usage[-1, 0]-usage[0, 0]),
        peak_rss_mb=usage[:, 2].max(), misses=warnings,
        max_sample_gap=np.diff(samples[:, 0]).max(), rtf=data['elapsed']/data['wall'],
        **motion(v, w, dt, 'actual_'))
    for topic in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel'):
        cmd = np.array([[float(r[k]) for k in ('sim_s', 'wall_s', 'v', 'w')]
                        for r in commands if r['topic'] == topic and
                        data['sim_start'] <= float(r['sim_s']) <= data['sim_start']+data['elapsed']])
        data[topic+'_count'] = len(cmd)
        if len(cmd):
            indices = np.searchsorted(cmd[:, 0], times, side='right')
            values = np.vstack(([0., 0.], cmd[:, 2:]))[indices]
            data.update(motion(*values.T, dt, topic+'_'))
        if topic == 'cmd_vel_nav' and len(cmd) > 1:
            interval = 1000*np.diff(cmd[:, 1])
            data.update(interval_mean_ms=interval.mean(), interval_p95_ms=np.percentile(interval, 95),
                        interval_p99_ms=np.percentile(interval, 99),
                        warnings_per_100_commands=100*warnings/len(cmd))
    return data
