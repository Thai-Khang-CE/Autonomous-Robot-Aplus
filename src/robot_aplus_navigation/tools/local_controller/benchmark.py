"""Run sequential trials. A completed action, including a failure, is never rerolled."""
import argparse
import csv
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess as sp
import time

import yaml

from prepare import digest, prepare

HERE = Path(__file__).resolve().parent
MODES = ('dwb', 'mppi', 'rpp')
TARGETS = {'pilot': 27, 'official': 4200, 'official252': 252, 'official420': 420}


def plan(routes, phase):
    split = 'validation' if phase == 'pilot' else 'test'
    routes = sorted((r for r in routes if r['split'] == split),
                    key=lambda r: (r['case'], r['world'].split('_')[-1], r['world']))
    if phase in ('official252', 'official420'):
        cases = {'route_01', 'route_02', 'route_08'}
        if phase == 'official420':
            cases.update(('route_04', 'route_06'))
        routes = [r for r in routes if r['case'] in cases]
        worlds = {r['world'] for r in routes}
        expected = 28 * len(cases)
        if (len(worlds) != 28 or len(routes) != expected or
                len({(r['world'], r['case']) for r in routes}) != expected):
            raise ValueError(f'Expected {sorted(cases)} in each of 28 test worlds')
    for rep in range(5 if phase == 'official' else 1):
        for index, r in enumerate(routes):
            key = r['world'] + '_' + r['case']
            seed = int(hashlib.sha256(f'{key}-{rep}'.encode()).hexdigest()[:7], 16)
            for k in range(3):
                mode = MODES[(rep+index+k) % 3]
                yield dict(phase=phase, world=r['world'], route=key, repeat=rep+1,
                           mode=mode, seed=seed,
                           start=[float(r['start_'+a]) for a in 'xy'],
                           goal=[float(r['goal_'+a]) for a in 'xy'])


def stop(p, out):
    if p.poll() is not None:
        return
    # Noninteractive launch forwards SIGINT to its own children. Signalling
    # the entire group here would deliver a second interrupt during cleanup.
    p.send_signal(signal.SIGINT)
    for sig, delay in [(signal.SIGTERM, 15), (signal.SIGKILL, 4)]:
        try:
            p.wait(timeout=delay)
            return
        except sp.TimeoutExpired:
            with (out / 'cleanup.log').open('a') as f:
                print(p.pid, sig, file=f)
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                pass
    p.wait(timeout=5)


def pause_gazebo(env, out):
    """Wait for paused world statistics before stopping the isolated launch."""
    if not env.get('GZ_PARTITION', '').startswith('lpc_'):
        return
    with (out / 'pause.log').open('w') as log:
        try:
            sp.run(['gz', 'service', '-s', '/world/aplus/control', '--reqtype',
                    'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '2000', '--req', 'pause: true'], env=env,
                   stdout=log, stderr=sp.STDOUT, timeout=5, check=True)
            # A service acknowledgement can precede the actual pause.
            for _ in range(2):
                stats = sp.run(['gz', 'topic', '-e', '-t', '/world/aplus/stats', '-n', '2'],
                               env=env, stdout=sp.PIPE, stderr=log, text=True,
                               timeout=4, check=True)
                if stats.stdout.count('paused: true') >= 2:
                    print('World paused', file=log)
                    return
            print('Pause not confirmed', file=log)
        except (sp.SubprocessError, OSError) as exc:
            # Always allow launch cleanup, even if the server is already down.
            print(exc, file=log)


def run_trial(root, out, job, domain):
    x, y = map(str, job['start'])
    world = root / 'inputs' / job['world'] / job['world']
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), GZ_PARTITION=f'lpc_{os.getpid()}_{time.time_ns()}',
               ROS_LOG_DIR=str(out / 'ros'), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               LPC_ROOT=str(root), LPC_SEED=str(job['seed']), LPC_WORLD=str(world)+'.sdf',
               LPC_X=x, LPC_Y=y, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', LP_NUM_THREADS='2')
    (out / 'trial.json').write_text(json.dumps(job))
    processes = []

    def launch(label, *args):
        with (out / (label+'.log')).open('w') as log:
            p = sp.Popen(args, stdout=log, stderr=sp.STDOUT, env=env, start_new_session=True)
        processes.append(p)
        return p

    def run(label, timeout, *args):
        p = launch(label, *args)
        if p.wait(timeout=timeout):
            raise RuntimeError(label)

    try:
        sim = launch('sim', 'ros2', 'launch', '--noninteractive', HERE / 'simulation.launch.py')
        run('scan', 35, 'ros2', 'topic', 'echo', '--once', '--field', 'header',
            '--qos-reliability', 'best_effort', '/scan', 'sensor_msgs/msg/LaserScan')
        params = root / 'config/nav2_params.yaml'
        auto_pose = yaml.safe_load(params.read_text())['amcl']['ros__parameters']['set_initial_pose']
        launch('nav', 'ros2', 'launch', '--noninteractive', root / 'navigation.launch.py',
                     'controller:='+job['mode'], 'map:='+str(world)+'.map.yaml',
                     'params_file:='+str(params), 'set_initial_pose:='+str(auto_pose).lower(),
                     'initial_pose_x:='+x, 'initial_pose_y:='+y, 'use_composition:=false', 'autostart:=false')
        init_args = ('ros2', 'run', 'robot_aplus_navigation', 'initialize_amcl.py',
                     '--ros-args', '-p', 'use_sim_time:=true', '-p', 'initial_pose_x:='+x,
                     '-p', 'initial_pose_y:='+y)
        # Delay SetInitialPose and its state queries until localization is active.
        ready_args = () if auto_pose else ('--initialize', out / 'init.log')
        run('ready', 135, 'python3', HERE / 'readiness.py', '--startup', *ready_args)
        if auto_pose:
            run('init', 45, *init_args)
        run('probe', 1500, 'python3', HERE / 'probe.py', out)
    finally:
        for p in reversed(processes):
            if p is sim and p.poll() is None:
                pause_gazebo(env, out)
            stop(p, out)


def complete_samples(file):
    # Apply the same acquisition criterion to all outcomes, even success.
    if not file.exists():
        return False
    with file.with_name('poses.csv').open() as f:
        times = [float(r['sim_s']) for r in csv.DictReader(f)]
    gaps = [t-s for s, t in zip(times, times[1:])]
    if gaps and min(gaps) > 0 and max(gaps) <= .2000001:
        return True
    reason = f'Invalid ground truth intervals: {min(gaps, default=0)} to {max(gaps, default=0)} s'
    file.with_name('infra_error.txt').write_text(reason)
    file.rename(file.with_name('incomplete.json'))
    print(file.parent, reason, flush=True)
    return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase', choices=TARGETS)
    parser.add_argument('--root', type=Path, default=Path('Evaluation_LPC'))
    parser.add_argument('--gpl', type=Path, default=Path('Evaluation_GPL'))
    parser.add_argument('--domain', type=int, default=84)
    parser.add_argument('--lpc840', action='store_true',
                        help='Use the frozen LPC 840 controller and Nav2 parameters')
    args = parser.parse_args()
    root = args.root.resolve()
    if not __debug__:
        raise RuntimeError('Run with Python assertions enabled')
    root.mkdir(exist_ok=True, parents=True)
    lock = (root / 'run.lock').open('w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    prepare(root, args.gpl, lpc840=args.lpc840)
    (root / 'paths').mkdir(exist_ok=True)
    if args.phase != 'pilot' and (not (root / 'pilot.verified').is_file() or
            (root / 'pilot.verified').read_text() != digest(root / 'manifest.json')):
        raise RuntimeError('Pilot audit required')
    jobs = list(plan(json.loads((root / 'routes.json').read_text()), args.phase))
    counts = {mode: {} for mode in MODES}
    elapsed = []

    def record_progress(file, number):
        row = json.loads(file.read_text())
        outcomes = counts[row['mode']]
        outcomes[row['outcome']] = outcomes.get(row['outcome'], 0)+1
        total = file.parent / 'total_s'
        if total.exists():
            elapsed.append(float(total.read_text()))
        eta_h = (len(jobs)-number)*sum(elapsed)/max(1, len(elapsed))/3600
        progress = dict(phase=args.phase, completed=number, target=len(jobs), counts=counts,
                        updated_utc=time.strftime('%Y-%m-%d %H:%M:%S', time.gmtime()),
                        estimate_hours=round(eta_h, 1), latest=str(file.relative_to(root)))
        tmp = root / 'progress.tmp'
        tmp.write_text(json.dumps(progress, indent=2))
        tmp.replace(root / 'progress.json')

    for i, job in enumerate(jobs, 1):
        trial = root / 'raw' / args.phase / job['route'] / str(job['repeat']) / job['mode']
        trial.mkdir(parents=True, exist_ok=True)
        done = [p for p in trial.glob('*/result.json') if complete_samples(p)]
        if done:
            assert len(done) == 1
            record = json.loads(done[0].read_text())
            ref = root / 'paths' / (job['route']+'.json')
            assert record['path_sha256'] == hashlib.sha256(ref.read_bytes()).hexdigest()
            assert all(record_data == record[k] for k, record_data in job.items())
            record_progress(done[0], i)
            continue
        for attempt in range(6):
            if attempt >= 3:
                time.sleep(10*attempt)
            out = trial / ('attempt_'+str(time.time_ns()))
            out.mkdir()
            print(time.ctime(), i, '/', len(jobs), out.relative_to(root), flush=True)
            start = time.monotonic()
            try:
                run_trial(root, out, job, args.domain)
            except (RuntimeError, TimeoutError, sp.TimeoutExpired) as exc:
                print(exc, flush=True)
                (out / 'infra_error.txt').write_text(str(exc))
            (out / 'total_s').write_text(str(time.monotonic()-start))
            if complete_samples(out / 'result.json'):
                record_progress(out / 'result.json', i)
                print((out / 'result.json').read_text().replace('\n', ''), flush=True)
                break
            if (out / 'sent').exists() and not (out / 'incomplete.json').exists():
                raise RuntimeError(f'Interrupted after dispatch, review {out}')
        else:
            raise RuntimeError(f'Six infrastructure failures: {trial}')
    print(args.phase, 'complete', flush=True)


if __name__ == '__main__':
    main()
