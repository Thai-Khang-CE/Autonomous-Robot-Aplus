from pathlib import Path
import sys
import pytest
pytest.importorskip("rclpy")
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import verify_stage_c_navigation_prearm as runner
from robot_aplus_rl.stage_c_readiness import WatchdogStatus


def observer():
    node=object.__new__(runner.ReadinessObserver)
    for name in ("clock_received","scan_received","odom_received","tf_received","watchdog_received"):
        setattr(node,name,9.99)
    for name in ("clock_count","scan_count","odom_count","tf_count"):setattr(node,name,2)
    node.clock_rewinds=0;node.scan_invalid=0
    node.clock_sim=node.scan_sim=node.odom_sim=1.
    node.odom_pose=(0.,0.,0.)
    node.tf_latest_by_pair={("odom","base_footprint"):(9.99,1.)}
    node.require_map_odom_tf=False;node.amcl_transform_tolerance_s=.3
    node.boot_id="boot";node.watchdog_epoch=0;node.epoch_started_wall=9.
    node.watchdog=WatchdogStatus("leased",9.99,1.,"boot",0,42,True)
    return node


def test_callback_update_after_now_cannot_make_recent_data_falsely_stale(monkeypatch):
    node=observer()
    def now_with_concurrent_callback():
        # The callback becomes visible after the reader's time sample. A coherent
        # snapshot must retain the already-read recent data, not mix the two.
        node.clock_received=10.000001
        node.watchdog_received=10.000002
        node.tf_latest_by_pair[("odom","base_footprint")]=(10.000003,1.)
        return 10.
    monkeypatch.setattr(runner.time,"monotonic",now_with_concurrent_callback)
    assert node.freshness_failures(allow_leased=True)==[]


@pytest.mark.parametrize("stamp,expected",[(9.71,False),(9.69,True),(10.001,True)])
def test_snapshot_keeps_strict_stale_and_future_rejection(monkeypatch,stamp,expected):
    node=observer();node.scan_received=stamp
    monkeypatch.setattr(runner.time,"monotonic",lambda:10.)
    assert ("scan_stale" in node.freshness_failures(allow_leased=True)) is expected


def test_previous_epoch_status_cannot_authorize_a_snapshot(monkeypatch):
    node=observer();node.watchdog_epoch=1
    monkeypatch.setattr(runner.time,"monotonic",lambda:10.)
    assert "watchdog_wrong_clock_domain_or_epoch" in node.freshness_failures(allow_leased=True)
