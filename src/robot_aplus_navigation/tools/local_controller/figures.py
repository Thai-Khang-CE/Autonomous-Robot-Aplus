"""Plot audited observations, retaining failures and paired trajectories."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml

MODES = ['dwb', 'mppi', 'rpp']
COLORS = ['#2161ae', '#c35717', '#07846e']
FAMILIES = ['open', 'narrow', 'indoor']


def figure(root, phase):
    with (root/'metrics'/phase/'trials.csv').open() as f:
        rows = list(csv.DictReader(f))
    dest = root/'figures'/phase
    dest.mkdir(exist_ok=True, parents=True)
    plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False,
                         'font.size': 10, 'axes.titleweight': 'bold'})
    fields = [('success', 'Success rate (%)'), ('elapsed', 'Completion time (s)'),
              ('rmse_cm', 'Path tracking RMSE (cm)'), ('goal_cm', 'Final position error (cm)'),
              ('gap_min_cm', 'Minimum clearance (cm)'), ('length_ratio', 'Path length ratio'),
              ('actual_jerk_rms', 'Jerk RMS (m/s³)'), ('cpu_pct', 'Controller server CPU usage (%)'),
              ('misses', 'Missed control cycles')]
    fig, axes = plt.subplots(3, 3, figsize=(14, 10))
    for ax, (field, title) in zip(axes.flat, fields):
        for i, (mode, color) in enumerate(zip(MODES, COLORS)):
            for j, family in enumerate(FAMILIES):
                subset = [r for r in rows if r['family'] == family and r['mode'] == mode]
                x = j + (i-1)*.25
                if not subset:
                    continue
                ok = [r for r in subset if r['outcome'] == 'success']
                if field == 'success':
                    ax.bar(x, 100*len(ok)/len(subset), color=color, width=.21)
                    ax.set_ylim(0, 109)
                    ax.text(x, 100*len(ok)/len(subset)+1, f'{len(ok)}/{len(subset)}',
                            fontsize=7, ha='center')
                    continue
                vals = [float(r[field]) for r in (subset if field in ('cpu_pct', 'misses') else ok)]
                if not vals:
                    continue
                if phase == 'pilot':
                    ax.scatter([x]*len(vals), vals, s=22, color=color, alpha=.8)
                    ax.plot([x-.08, x+.08], [np.median(vals)]*2, lw=2, color=color)
                else:
                    ax.boxplot(vals, positions=[x], widths=.19, patch_artist=True,
                               boxprops=dict(facecolor=color, alpha=.7),
                               medianprops=dict(color='black'), flierprops=dict(markersize=1.5))
        ax.set_xticks(range(3), [f.capitalize() for f in FAMILIES])
        ax.set_xlim(-.55, 2.55)
        ax.set_title(title, loc='left', fontsize=11)
        ax.grid(axis='y', alpha=.18)
    label = 'Pilot' if phase == 'pilot' else 'Held-out benchmark'
    fig.suptitle(f'{label}   /   A* and FollowPath   /   {len(rows)} trials', x=.055, ha='left',
                 fontsize=17, weight='bold')
    for mode, color in zip(MODES, COLORS):
        axes[0, 0].plot([], [], color=color, lw=5, label=mode.upper())
    fig.legend(loc='upper right', ncol=3, frameon=False)
    fig.text(.05, .01, 'Motion metrics include successful trials only. CPU usage and missed cycles include all trials.')
    fig.tight_layout(rect=[.02, .035, .98, .95], h_pad=2)
    fig.savefig(dest/'overview.png', dpi=155)
    plt.close(fig)
    outcomes = sorted({r['outcome'] for r in rows})
    fig, ax = plt.subplots(figsize=(9, 3))
    offset = np.zeros(3)
    for outcome in outcomes:
        counts = Counter(r['mode'] for r in rows if r['outcome'] == outcome)
        values = [counts[m] for m in MODES]
        ax.barh([m.upper() for m in MODES], values, left=offset, label=outcome)
        offset += values
    ax.set_title('Trial outcomes by controller', loc='left')
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.12), ncol=4, frameon=False)
    fig.tight_layout()
    fig.savefig(dest/'outcomes.png', dpi=155)
    plt.close(fig)
    fig, axes = plt.subplots(3, 3, figsize=(13, 11))
    for ax, (family, num) in zip(axes.flat, [(f, n) for f in FAMILIES for n in ('01', '02', '08')]):
        world = family+('_validation_00' if phase == 'pilot' else '_held_out_test_00')
        route = world+'_route_'+num
        items = [r for r in rows if r['route'] == route and r['repeat'] == '1']
        if not items:
            ax.set_visible(False)
            continue
        folder = root/'inputs'/world
        meta = yaml.safe_load((folder/(world+'.map.yaml')).read_text())
        x, y = meta['origin'][:2]
        res = meta['resolution']
        with Image.open(folder/meta['image']) as image:
            ax.imshow(image, cmap='gray', vmin=0, vmax=255, interpolation='nearest',
                      extent=[x, x+image.width*res, y, y+image.height*res])
        path = np.array(json.loads((root/'paths'/(route+'.json')).read_text()))[:, :2]
        ax.plot(*path.T, '--', color='#222', lw=1.8, label='A*', zorder=5)
        for mode, color in zip(MODES, COLORS):
            for r in items:
                if r['mode'] != mode:
                    continue
                poses = np.loadtxt(root/r['folder']/'poses.csv', delimiter=',', skiprows=1)
                ax.plot(poses[:, 1], poses[:, 2], lw=2, color=color, label=mode.upper())
                if r['outcome'] != 'success':
                    ax.scatter(*poses[-1, 1:3], marker='x', color=color, s=50, zorder=7)
        ax.scatter(*path[0], color='#293344', s=32, zorder=6)
        ax.scatter(*path[-1], color='#ffbf29', edgecolor='k', marker='*', s=105, zorder=6)
        ax.set_title(f'{family.capitalize()}   /   Route {num}', loc='left', fontsize=11)
        ax.set_aspect('equal')
    fig.suptitle('Gazebo trajectories   /   First run', x=.06, ha='left',
                 fontsize=16, weight='bold')
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc='upper right', ncol=4, frameon=False)
    fig.text(.06, .012, 'Distances in meters. Circles mark starts, stars mark goals, and crosses mark the final positions of failed trials.')
    fig.tight_layout(rect=[.02, .035, .98, .95])
    fig.savefig(dest/'paths.png', dpi=170)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('phase', choices=('pilot', 'official', 'official252', 'official420'))
    parser.add_argument('--root', type=Path, default=Path('Evaluation_LPC'))
    args = parser.parse_args()
    figure(args.root, args.phase)
