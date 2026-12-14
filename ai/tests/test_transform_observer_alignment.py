"""Exercise real ROS TF callback extraction and the actual readiness gate."""
from collections import deque
from types import SimpleNamespace
import pytest
pytest.importorskip("rclpy")
import verify_navigation_safety as runner
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from robot_aplus_rl.navigation_readiness import WatchdogStatus
from robot_aplus_rl.transform_sample_selection import TRANSFORM_HISTORY_CAPACITY


def observer():
    node=object.__new__(runner.ReadinessObserver)
    for name in ("clock_received","scan_received","odom_received","tf_received","watchdog_received"):
        setattr(node,name,9.99)
    for name in ("clock_count","scan_count","odom_count","tf_count"):
        setattr(node,name,2)
    node.clock_rewinds=0;node.scan_invalid=0
    node.clock_sim=node.scan_sim=node.odom_sim=70.398
    node.clock_sim_ns=70_398_000_000
    node.clock_previous=70.398
    node.odom_pose=(0.,0.,0.)
    node.tf_latest_by_pair={("odom","base_footprint"):(9.99,70.398)}
    node.require_map_odom_tf=True;node.amcl_transform_tolerance_s=1.
    node.boot_id="boot";node.watchdog_epoch=0;node.epoch_started_wall=9.
    node.watchdog=WatchdogStatus("leased",9.99,70.398,"boot",0,42,True)
    node.map_odom_history=deque(maxlen=TRANSFORM_HISTORY_CAPACITY)
    node.tf_alignment_rows=[];node.tf_alignment_fallback_count=0
    node.tf_alignment_records_omitted=0
    node.tf_pairs=set();node.tf_rows=[];node.tf_pair_rows=[];node.map_odom_rows=[]
    node.clock_rows=[];node.nav2_pending_command=None
    return node


def tf(stamp_ns, x):
    value=TransformStamped()
    value.header.frame_id="map";value.child_frame_id="odom"
    value.header.stamp.sec, value.header.stamp.nanosec=divmod(stamp_ns,1_000_000_000)
    value.transform.translation.x=x
    value.transform.rotation.w=1.
    return TFMessage(transforms=[value])


def test_actual_callbacks_keep_pose_and_stamp_coherent_until_clock_confirmation(monkeypatch):
    node=observer()
    monkeypatch.setattr(runner.time,"monotonic",lambda:9.97)
    node._on_tf(tf(71_368_000_000,1.))
    monkeypatch.setattr(runner.time,"monotonic",lambda:9.99)
    node._on_tf(tf(71_400_000_000,2.))
    monkeypatch.setattr(runner.time,"monotonic",lambda:10.)
    assert node.freshness_failures(allow_leased=True)==[]
    assert node.tf_alignment_fallback_count==1
    assert node.tf_alignment_rows[0]["selected_stamp_sim_s"]==71.368
    assert node.tf_alignment_rows[0]["latest_stamp_sim_s"]==71.4
    selected=node.synchronized_map_odom_sample()
    assert selected.pose_2d[0]==1. and selected.stamp_sim_s==71.368
    assert node.map_odom_transform[0]==2.  # Raw latest remains diagnostic.
    assert node.last_freshness_evaluation["map_odom_selected"]["pose_2d"][0]==1.
    node._on_clock(SimpleNamespace(clock=SimpleNamespace(sec=70,nanosec=404000000)))
    selected=node.synchronized_map_odom_sample()
    assert selected.pose_2d[0]==2. and selected.stamp_sim_s==71.4


def test_clock_rewind_clears_authorization_cache_but_preserves_raw_tf_evidence(monkeypatch):
    node=observer()
    monkeypatch.setattr(runner.time,"monotonic",lambda:9.99)
    node._on_tf(tf(71_368_000_000,1.))
    assert len(node.map_odom_history)==len(node.map_odom_rows)==1
    monkeypatch.setattr(runner.time,"monotonic",lambda:10.)
    node._on_clock(SimpleNamespace(clock=SimpleNamespace(sec=1,nanosec=0)))
    assert node.clock_rewinds==1 and not node.map_odom_history
    assert len(node.map_odom_rows)==1
    assert node.synchronized_map_odom_sample() is None
    assert "clock_invalid" in node.freshness_failures(allow_leased=True)
