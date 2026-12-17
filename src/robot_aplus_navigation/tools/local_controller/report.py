"""Audit trial identities, raw samples and paired path hashes before publishing."""
import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import statistics

import numpy as np

from benchmark import MODES, TARGETS, plan
from metrics import metrics
from prepare import digest, prepare


def save_csv(path, rows):
    tmp = path.with_suffix('.tmp')
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with tmp.open('w') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    tmp.replace(path)


def key(job):
    return job['route'], job['repeat'], job['mode']


def check(job, row):
    for k, expected in job.items():
        if row[k] != expected:
            raise ValueError(f'{key(job)} {k} {row[k]} vs {expected}')
    ok = (row['status'] == 4 and row['error'] == 0 and row['contacts'] == 0 and
          row['settled'] and row['goal_m'] <= .15 and row['yaw_rad'] <= .15 and
          row['elapsed'] <= row['timeout'])
    if (row['outcome'] == 'success') != ok:
        raise ValueError(f'Inconsistent outcome {key(job)}')
    if row['elapsed'] > 1 and row['outcome'] == 'success':
        if any(row[t+'_count'] == 0 for t in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel')):
            raise ValueError(f'Missing commands {key(job)}')
    if row['max_sample_gap'] > .2000001:
        raise ValueError(f'Incomplete ground truth {key(job)}')


def shutdown_warning(folder):
    for name in ('nav.log', 'sim.log', 'probe.log'):
        log = (folder / name).read_text(errors='replace')
        if any(text in log for text in ('process has died', 'failed to terminate',
                                        'terminate called without an active exception')):
            return True
    status = folder / 'observer_exit.txt'
    return ((folder / 'cleanup.log').exists() or
            (status.exists() and status.read_text().strip() != '0'))


def write_markdown(dest, phase, rows, retries, target, pairs):
    """Keep generated reports separate from manually annotated campaign reports."""
    titles = {'pilot': 'Pilot', 'official252': 'Official benchmark (252 trials)',
              'official': 'Official benchmark', 'official420': 'Official benchmark (420 trials)'}
    passed = [r for r in rows if r['outcome'] == 'success']
    counts = Counter((r['route'], r['repeat']) for r in passed)
    common = {k for k, n in counts.items() if n == len(MODES)}
    lines = [
        f'# {titles[phase]} | A* and FollowPath', '',
        f'**{len(passed)}/{len(rows)} recorded trials passed.** '
        f'The campaign has recorded {len(rows)} of {target} scheduled trials '
        f'across {len({r["world"] for r in rows})} worlds.', '',
        'A pass requires FollowPath to succeed within the deadline, a stable stop, '
        'no collisions and final Gazebo errors within 15 cm and 0.15 rad. '
        'Strict passes also meet both limits of 5 cm and 0.08 rad.', '',
        '## Outcomes by controller', '',
        '| Controller | Passed | Success rate | Strict passes | Stuck | Timed out | Collisions |',
        '|---|---:|---:|---:|---:|---:|---:|',
    ]
    for mode in MODES:
        group = [r for r in rows if r['mode'] == mode]
        if not group:
            continue
        outcomes = Counter(r['outcome'] for r in group)
        strict = sum(r['outcome'] == 'success' and r['goal_m'] <= .05 and
                     abs(r['yaw_rad']) <= .08 for r in group)
        n = len(group)
        lines.append(f"| {mode.upper()} | {outcomes['success']}/{n} | "
                     f"{100*outcomes['success']/n:.1f}% | {strict}/{n} | "
                     f"{outcomes['stuck']} | {outcomes['timeout']} | {outcomes['collision']} |")
    lines.extend(['', '## Matched performance', '',
                  f'All three controllers succeeded on {len(common)} matched route and repeat '
                  'combinations. Means below use only those trials. Time follows the simulation '
                  'clock. CPU usage covers the controller server as a percentage of one core.', ''])
    if common:
        lines.extend(['| Controller | Time (s) | XY error (cm) | Yaw error (°) | '
                      'Path RMSE (cm) | RMS jerk (m/s³) | CPU (%) |',
                      '|---|---:|---:|---:|---:|---:|---:|'])
        for mode in MODES:
            group = [r for r in passed if r['mode'] == mode and
                     (r['route'], r['repeat']) in common]
            values = []
            for field in ('elapsed', 'goal_cm', 'yaw_deg', 'rmse_cm', 'actual_jerk_rms', 'cpu_pct'):
                data = [r[field] for r in group if r.get(field) is not None]
                values.append(f'{statistics.mean(data):.2f}' if data else 'N/A')
            lines.append(f'| {mode.upper()} | ' + ' | '.join(values) + ' |')
        lines.append('')
    if pairs:
        lines.extend(['## Paired differences in success rates', '',
                      'Differences are in percentage points. The 95% confidence intervals '
                      'use 5,000 bootstrap samples clustered by world.', ''])
        for r in pairs:
            if r['metric'] == 'success':
                lines.append(f"- {r['a'].upper()} minus {r['b'].upper()} "
                             f"{100*r['a_minus_b']:+.2f} (95% CI "
                             f"{100*r['ci_low']:+.2f} to {100*r['ci_high']:+.2f}).")
        lines.extend(['', '[Paired comparisons](paired.csv)', ''])
    lines.extend(['## Diagnostics', '',
                  f"Other attempts recorded: {len(retries)}. "
                  f"Shutdown warnings: {sum(r['shutdown_warning'] for r in rows)}. "
                  f"Missed control cycles: {sum(r['misses'] for r in rows)}.", '',
                  '[Trial data](trials.csv) · [Summary](summary.csv) · '
                  '[Infrastructure log](infrastructure.csv)', ''])
    tmp = dest / 'REPORT.md.tmp'
    tmp.write_text('\n'.join(lines), encoding='utf-8')
    tmp.replace(dest / 'REPORT.md')


def export(root, phase, partial=False):
    prepare(root, None)
    jobs = list(plan(json.loads((root/'routes.json').read_text()), phase))
    expected = {key(j): j for j in jobs}
    target = TARGETS[phase]
    if len(expected) != target or len(jobs) != target:
        raise ValueError('Invalid experiment design')
    rows, retries = [], []
    base = root / 'raw' / phase
    dest = root / 'metrics' / phase
    dest.mkdir(exist_ok=True, parents=True)
    for file in sorted(base.glob('*/*/*/attempt_*/trial.json')):
        folder = file.parent
        job = json.loads(file.read_text())
        if not (folder / 'result.json').exists():
            error = folder/'infra_error.txt'
            retries.append(dict(**job, folder=str(folder.relative_to(root)),
                                dispatched=(folder/'sent').exists(),
                                reason=error.read_text() if error.exists() else 'interrupted or pending'))
            continue
        row = metrics(root, folder)
        check(expected.pop(key(job)), row)
        row['folder'] = str(folder.relative_to(root))
        row['total_s'] = float((folder/'total_s').read_text()) if (folder/'total_s').exists() else None
        row['shutdown_warning'] = shutdown_warning(folder)
        rows.append(row)
    if expected and not partial:
        raise ValueError(f'Missing {len(expected)} trials')
    if not rows:
        raise ValueError('No results')
    save_csv(dest / 'trials.csv', rows)
    save_csv(dest / 'infrastructure.csv', retries)
    summary = []
    for family in ('all', 'open', 'narrow', 'indoor'):
        for mode in MODES:
            selected = [r for r in rows if r['mode'] == mode and family in ('all', r['family'])]
            if not selected:
                continue
            outcomes = Counter(r['outcome'] for r in selected)
            entry = dict(family=family, mode=mode, n=len(selected),
                         success_pct=100*outcomes['success']/len(selected))
            entry.update({k: outcomes[k] for k in
                          ('success', 'collision', 'timeout', 'stuck', 'aborted', 'pose_error', 'unsettled')})
            entry.update(misses=sum(r['misses'] for r in selected),
                         near_pct=100*statistics.mean(r['near'] for r in selected),
                         shutdown_warnings=sum(r['shutdown_warning'] for r in selected))
            for name in ('elapsed', 'amcl_rmse_cm', 'goal_cm', 'yaw_deg', 'rmse_cm', 'ds_rmse_cm', 'length_ratio',
                         'gap_min_cm', 'actual_jerk_rms', 'actual_angular_jerk_rms', 'cpu_pct',
                         'peak_rss_mb', 'rtf', 'interval_p95_ms', 'total_s'):
                infrastructure = name in ('cpu_pct', 'peak_rss_mb', 'rtf', 'interval_p95_ms', 'total_s')
                values = [r[name] for r in selected if r.get(name) is not None and
                          (infrastructure or r['outcome'] == 'success')]
                if values:
                    entry[name+'_mean'] = statistics.mean(values)
                    entry[name+'_median'] = statistics.median(values)
                    entry[name+'_sd'] = statistics.stdev(values) if len(values) > 1 else None
            summary.append(entry)
    save_csv(dest / 'summary.csv', summary)
    pairs = paired(root, rows, dest) if not expected and phase != 'pilot' else []
    write_markdown(dest, phase, rows, retries, target, pairs)
    if not expected:
        (root / (phase+'.verified')).write_text(digest(root/'manifest.json'))
    print(f'{phase}: {len(rows)}/{target}, {len(retries)} other attempts')
    for r in summary:
        if r['family'] == 'all':
            print(r['mode'], r['success'], '/', r['n'], 'success,', r['collision'], 'collisions')
    return rows


def paired(root, rows, dest):
    """Paired cluster bootstrap. Resample worlds, not individual repetitions."""
    rng = np.random.default_rng(4200)
    records = []
    for field in ('success', 'collision', 'elapsed', 'rmse_cm', 'goal_cm', 'gap_min_cm',
                  'actual_jerk_rms', 'cpu_pct'):
        by_world = defaultdict(lambda: defaultdict(dict))
        for row in rows:
            by_world[row['world']][row['route'], row['repeat']][row['mode']] = row
        for a, b in (('dwb', 'mppi'), ('dwb', 'rpp'), ('mppi', 'rpp')):
            counts, totals = [], []
            for group in by_world.values():
                diffs = []
                for trial in group.values():
                    x, y = trial[a], trial[b]
                    if field in ('success', 'collision'):
                        diffs.append(int(x['outcome'] == field)-int(y['outcome'] == field))
                    elif field == 'cpu_pct' or x['outcome'] == y['outcome'] == 'success':
                        diffs.append(x[field]-y[field])
                if diffs:
                    counts.append(len(diffs))
                    totals.append(sum(diffs))
            if not counts:
                continue
            draws = rng.integers(0, len(counts), (5000, len(counts)))
            boot = np.array(totals)[draws].sum(axis=1) / np.array(counts)[draws].sum(axis=1)
            lo, hi = np.percentile(boot, [2.5, 97.5])
            records.append(dict(metric=field, a=a, b=b, pairs=sum(counts), worlds=len(counts),
                                a_minus_b=sum(totals)/sum(counts), ci_low=lo, ci_high=hi))
    save_csv(dest/'paired.csv', records)
    return records


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('phase', choices=TARGETS)
    parser.add_argument('--partial', action='store_true')
    parser.add_argument('--root', type=Path, default=Path('Evaluation_LPC'))
    args = parser.parse_args()
    export(args.root, args.phase, args.partial)
