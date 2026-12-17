#!/usr/bin/env python3
"""Collect paths and metrics against a running map-specific planner."""
import argparse
import csv
import math
from pathlib import Path
import sys
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import ComputePathToPose
from PIL import Image
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'global_planner'))
from plan_metrics import Probe, save_rows

CASES={
    'indoor':[('straight',(0,-.5),(0,.5)),('wall',(0,2),(2,2)),('desk',(0,0),(3.8,-2.8))],
    'routes':[('routes',(-3,.25),(3,.25))],
    'passages':[(k,(-2,y),(2,y)) for k,y in [('sealed',-3),('025',-1),('040',1),('065',3)]],
    'open':[('open_straight',(-3,-3),(3,3))],
    'obstacle':[('detour',(-3,0),(3,0))],
    'disconnected':[('unreachable',(-3,0),(3,0))],
    'maze':[('zigzag',(-3,-3),(3,3))],
}


def check_grid_based(probe, output):
    """Exercise the compatibility planner on the indoor map before timing either algorithm."""
    cases = {name: (start, goal) for name, start, goal in CASES['indoor']}
    start, goal = cases['wall']
    row, points = probe.request('GridBased', start, goal)
    assert row['status'] == GoalStatus.STATUS_SUCCEEDED and len(points) >= 2
    assert max(row['start_err_m'], row['end_err_m']) <= probe.grid.info.resolution
    crossings = [float(y + (1 - x) * (v - y) / (u - x))
                 for (x, y), (u, v) in zip(points, points[1:])
                 if min(x, u) <= 1 < max(x, u)]
    assert crossings and all(abs(y) < 1 for y in crossings), crossings
    assert row['circle_ok'], (row['clearance_lb_m'], probe.radius)

    blocked, path = probe.request('GridBased', start, cases['desk'][1])
    assert blocked['status'] == GoalStatus.STATUS_ABORTED and len(path) == 0
    assert blocked['error'] in (ComputePathToPose.Result.GOAL_OCCUPIED,
                                ComputePathToPose.Result.NO_VALID_PATH)
    with (output / 'GridBased.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('x_m', 'y_m'))
        writer.writerows(points)
    report = (f"Detour: {len(points)} poses, {row['length_m']:.3f} m, doorway y={crossings}, "
              f"center clearance >= {row['clearance_lb_m']:.4f} m, "
              f"footprint radius {probe.radius:.4f} m\n"
              f"Occupied desk goal rejected: {blocked['error']}\n")
    (output / 'regression.log').write_text(report)
    print(report, end='', flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('suite',choices=CASES)
    ap.add_argument('out',type=Path)
    ap.add_argument('--runs',type=int,default=10)
    ap.add_argument('--probe-clearance',action='store_true',
                    help='Record the circle result for the isolated G3 sensitivity experiment')
    args=ap.parse_args()
    if args.probe_clearance and args.suite!='routes': ap.error('Sensitivity study is only for G3')
    args.out.mkdir(exist_ok=True,parents=True)
    rclpy.init()
    n=rclpy.create_node('plan_benchmark')
    p=Probe(n)
    share=Path(get_package_share_directory('robot_aplus_navigation'))
    asset='aplus_indoor.png' if args.suite=='indoor' else f'fixtures/{args.suite}.png'
    pixels=np.array(Image.open(share/'maps'/asset))[::-1]
    reference=np.where(pixels==0,100,np.where(pixels==205,-1,0))
    assert p.grid.info.width==reference.shape[1]
    assert np.array_equal(reference.ravel(),np.array(p.grid.data)), 'Unexpected active map'
    if args.suite=='indoor':
        check_grid_based(p, args.out)
    if args.suite=='routes':
        print('Direct candidate',p.measure(np.array(CASES['routes'][0][1:])),flush=True)
    rows=[]
    paths=[]
    for case,start,goal in CASES[args.suite]:
        for xy,occupied in [(start,False),(goal,case=='desk')]:
            grid=p.grid.info
            ix=int((xy[0]-grid.origin.position.x)/grid.resolution)
            iy=int((xy[1]-grid.origin.position.y)/grid.resolution)
            assert 0<=ix<grid.width and 0<=iy<grid.height
            assert p.grid.data[iy*grid.width+ix]==(100 if occupied else 0)
        for run in range(args.runs):
            for key in (('Dijkstra','AStar') if run%2==0 else ('AStar','Dijkstra')):
                row,xy=p.request(key,start,goal)
                if case in ('sealed','desk','025','unreachable'): assert row['status']==6
                else:
                    assert row['center_ok'] and row['status']==4
                    if case!='040' and not args.probe_clearance: assert row['circle_ok']
                    if case in ('straight','open_straight'):
                        assert row['length_m']<=1.10*math.dist(start,goal)
                    if case=='wall':
                        direct=p.measure(np.array([start,goal]))
                        assert not direct['center_ok']
                        assert any(abs(y)<1 and abs(x-1)<.05 for x,y in xy)
                    if case=='detour':
                        direct=p.measure(np.array([start,goal]))
                        assert not direct['center_ok'] and row['length_m']>6.0
                rows.append(dict(case=case,run=run,**row))
                paths.extend((case,run,key,i,x,y) for i,(x,y) in enumerate(xy))
                if run==0: print(case,row,flush=True)
    save_rows(args.out/(args.suite+'-metrics.csv'),rows)
    with (args.out/(args.suite+'-paths.csv')).open('w',newline='') as f:
        w=csv.writer(f);w.writerow(('case','run','planner','i','x','y'));w.writerows(paths)
    n.destroy_node()
    rclpy.shutdown()


if __name__=='__main__':
    main()
