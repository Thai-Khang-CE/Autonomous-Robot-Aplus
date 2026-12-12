"""ROS action sampling and independent geometric checks on one master-grid snapshot."""
import csv
import math
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial import cKDTree


def wait(node, future, timeout=30):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError('Timed out waiting for Nav2')
    return future.result()


def pose(xy):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.pose.position.x, p.pose.position.y = map(float, xy)
    p.pose.orientation.w = 1.0
    return p


class Probe:
    def __init__(self, node):
        self.n = node
        self.raw = self.grid = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self,'grid',m), qos)
        node.create_subscription(Costmap, '/global_costmap/costmap_raw', lambda m: setattr(self,'raw',m), 1)
        self.client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
        srv = node.create_client(GetState, '/planner_server/get_state')
        assert srv.wait_for_service(timeout_sec=40)
        end = time.monotonic()+45
        while wait(node, srv.call_async(GetState.Request())).current_state.id != 3 or self.raw is None or self.grid is None:
            if time.monotonic()>end: raise TimeoutError('Planner or map not ready')
            rclpy.spin_once(node,timeout_sec=.2)
        assert self.client.wait_for_server(timeout_sec=10)
        cfg=Path(get_package_share_directory('robot_aplus_navigation'))/'config/nav2_params.yaml'
        params=yaml.safe_load(cfg.read_text())['global_costmap']['global_costmap']['ros__parameters']
        self.radius=max(math.hypot(abs(x)+params['footprint_padding'],abs(y)+params['footprint_padding'])
                        for x,y in yaml.safe_load(params['footprint']))

    def request(self, key, start, goal, actual=False):
        req = ComputePathToPose.Goal(goal=pose(goal),planner_id=key,use_start=not actual)
        if not actual: req.start=pose(start)
        begin=time.perf_counter()
        handle=wait(self.n,self.client.send_goal_async(req))
        assert handle.accepted
        action=wait(self.n,handle.get_result_async())
        latency=(time.perf_counter()-begin)*1000
        result=action.result
        points=np.array([(p.pose.position.x,p.pose.position.y) for p in result.path.poses]).reshape(-1,2)
        row=dict(planner=key,status=action.status,error=result.error_code,poses=len(points),
                 time_ms=result.planning_time.sec*1000+result.planning_time.nanosec/1e6,
                 latency_ms=latency,length_m=None,start_err_m=None,end_err_m=None,
                 clearance_lb_m=None,circle_ok=None,mean_raw=None,center_ok=None)
        if len(points):
            assert action.status==4 and result.error_code==0
            assert result.path.header.frame_id=='map' and all(p.header.frame_id=='map' for p in result.path.poses)
            assert np.isfinite(points).all()
            row.update(start_err_m=math.dist(points[0],start),end_err_m=math.dist(points[-1],goal))
            assert max(row['start_err_m'],row['end_err_m'])<=.051
            row.update(self.measure(points))
        else:
            assert action.status==6 and result.error_code in (206,208)
        return row,points

    def measure(self, points, allow_unknown=False):
        meta = self.raw.metadata
        resolution = meta.resolution
        origin = np.array([meta.origin.position.x, meta.origin.position.y])
        costs = np.array(self.raw.data).reshape(meta.size_y, meta.size_x)
        static = np.array(self.grid.data).reshape(self.grid.info.height, self.grid.info.width)
        assert costs.shape == static.shape and abs(resolution - self.grid.info.resolution) < 1e-6
        assert np.allclose(origin, [self.grid.info.origin.position.x, self.grid.info.origin.position.y])
        assert abs(abs(meta.origin.orientation.w) - 1) < 1e-6
        assert abs(abs(self.grid.info.origin.orientation.w) - 1) < 1e-6
        known_obstacles = (costs == 254) | (static >= 100)
        unknown = (costs == 255) | (static < 0)
        distances = np.linalg.norm(np.diff(points, axis=0), axis=1)
        pieces = [np.linspace(a, b, max(1, math.ceil(d / (resolution / 5))) + 1)[:-1]
                  for a, b, d in zip(points, points[1:], distances)]
        samples = np.vstack([*pieces, points[-1:]])
        indices = np.floor((samples - origin) / resolution).astype(int)
        upper = origin + resolution * np.array([meta.size_x, meta.size_y])
        assert ((samples >= origin) & (samples < upper)).all(), 'Path leaves the costmap'

        def clearance(mask):
            centers = origin + (np.argwhere(mask)[:, ::-1] + 0.5) * resolution
            bound = min((samples - origin).min(), (upper - samples).min())
            if len(centers):
                tree = cKDTree(centers)
                nearest, _ = tree.query(samples)
                for point, neighbors in zip(samples, tree.query_ball_point(
                        samples, nearest + resolution / math.sqrt(2))):
                    delta = np.maximum(abs(centers[neighbors] - point) - resolution / 2, 0)
                    bound = min(bound, np.linalg.norm(delta, axis=1).min())
            # The distance function is 1-Lipschitz; sample spacing is at most r/5.
            return float(bound - resolution / 10)

        physical_bound = clearance(known_obstacles | unknown)
        policy_bound = clearance(known_obstacles) if allow_unknown else physical_bound
        sampled_costs = costs[indices[:, 1], indices[:, 0]].astype(float)
        weights = np.linalg.norm(np.diff(samples, axis=0), axis=1)
        if weights.sum() > 0:
            mean_cost = np.average((sampled_costs[1:] + sampled_costs[:-1]) / 2, weights=weights)
        else:
            mean_cost = sampled_costs[0]
        allowed = (sampled_costs < 253) | (allow_unknown & (sampled_costs == 255))
        return dict(length_m=float(distances.sum()), clearance_lb_m=physical_bound,
                    circle_ok=bool(physical_bound > self.radius), mean_raw=float(mean_cost),
                    center_ok=bool(allowed.all() and policy_bound > 0))


def save_rows(filename,rows):
    with filename.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
