#!/usr/bin/env python3
"""Translate RViz poses into planning requests. Only the newest goal is displayed."""
from copy import deepcopy
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker


class PlanningGoal(Node):
    def __init__(self):
        super().__init__('planning_goal')
        self.declare_parameter('planner', 'both')
        self.offline = self.declare_parameter('offline', False).value
        self.client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.paths = {key: self.create_publisher(Path, '/planning/path/' + key, qos)
                      for key in ('Dijkstra', 'AStar')}
        self.markers = self.create_publisher(Marker, '/planning/markers', 10)
        self.notes = []
        self.sequence = 0
        self.create_subscription(PoseStamped, '/planning/goal', self.receive, 5)

    def marker(self, pose, ns, text=''):
        m = Marker(header=pose.header, pose=deepcopy(pose.pose), ns=ns)
        m.type = Marker.TEXT_VIEW_FACING if text else Marker.ARROW
        m.scale.x, m.scale.y, m.scale.z = 0.35, 0.10, 0.16
        m.color.a = 1.0
        m.color.r, m.color.g = (1.0, 0.4) if ns != 'start' else (0.2, 0.9)
        if text:
            m.pose.position.z += 0.4
            m.text = text
        self.markers.publish(m)

    def status(self, text):
        self.get_logger().info(text)
        self.marker(self.goal, 'status', text)

    def receive(self, msg):
        self.sequence += 1
        self.goal = msg
        self.notes = []
        for publisher in self.paths.values():
            empty = Path()
            empty.header.frame_id = 'map'
            publisher.publish(empty)
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = 'map'
        self.markers.publish(clear)
        if msg.header.frame_id != 'map' or not all(math.isfinite(v) for v in
                (msg.pose.position.x, msg.pose.position.y)):
            self.get_logger().error('Goal must be a finite pose in map')
            return
        self.marker(msg, 'goal')
        key = self.get_parameter('planner').value
        ids = list(self.paths) if key == 'both' else [key]
        if any(i not in self.paths for i in ids) or not self.client.server_is_ready():
            self.status('Invalid planner selection or planner unavailable')
            return
        self.send(self.sequence, ids)

    def send(self, seq, ids):
        if seq != self.sequence:
            return
        if not ids:
            self.status(' | '.join(self.notes))
            return
        key, *remaining = ids
        request = ComputePathToPose.Goal(goal=self.goal, planner_id=key, use_start=self.offline)
        if self.offline:
            request.start.header.frame_id = 'map'
            request.start.pose.orientation.w = 1.0
        self.status('Planning: ' + key)

        def finish(result=None, failure=''):
            if seq != self.sequence:
                return
            if result and result.status == GoalStatus.STATUS_SUCCEEDED and result.result.path.poses:
                path = result.result.path
                self.paths[key].publish(path)
                self.marker(path.poses[0], 'start')
                self.notes.append(f'{key}: {len(path.poses)} poses')
            else:
                if result:
                    code = result.result.error_code
                    names = ComputePathToPose.Result
                    reason = next((k for k in dir(names) if k.isupper() and getattr(names,k)==code), 'ERROR')
                    failure = f'{reason} {code} {result.result.error_msg}'.strip()
                self.notes.append(f'{key}: failed ({failure})')
            self.send(seq, remaining)

        def accepted(future):
            handle = future.result()
            if handle.accepted:
                handle.get_result_async().add_done_callback(lambda f: finish(f.result()))
            else:
                finish(failure='request rejected')

        self.client.send_goal_async(request).add_done_callback(accepted)


def main():
    rclpy.init()
    node = PlanningGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
