"""Drain Gazebo Transport independently of the ROS executor.

Send one batch per model pose to the trial process. Keep every obstacle
report, aggregating only identical contact pairs between pose samples.
"""
from collections import Counter
import json
import math
import sys
import threading
import time

from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

gz = Node()
pairs = Counter()
hits = []
lock = threading.Lock()


def stamp(t):
    return t.sec + t.nsec*1e-9


def contacts(msg):
    with lock:
        for c in msg.contact:
            pair = tuple(sorted((c.collision1.name, c.collision2.name)))
            pairs[pair] += 1
            if not any('floor_collision' in name for name in pair):
                hits.append((stamp(msg.header.stamp), pair))


def sample(msg):
    for p in msg.pose:
        if p.name != 'robot_aplus':
            continue
        q = p.orientation
        t = stamp(p.header.stamp) or stamp(msg.header.stamp)
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        with lock:
            row = [t, p.position.x, p.position.y, yaw]
            print(json.dumps([row, [[*k, v] for k, v in pairs.items()], hits]), flush=True)
            pairs.clear()
            hits.clear()


topics = [f'/bench/contact_{i:02}' for i in range(11)]
for topic in topics:
    assert gz.subscribe(Contacts, topic, contacts)
assert gz.subscribe(Pose_V, '/model/robot_aplus/pose', sample)
# EOF also terminates this observer if its parent unexpectedly disappears.
sys.stdin.buffer.read(1)
for topic in topics + ['/model/robot_aplus/pose']:
    gz.unsubscribe(topic)
# Let transport callbacks drain and destroy the native node while the
# Python interpreter and the callback registrations are still alive.
time.sleep(.2)
del gz
