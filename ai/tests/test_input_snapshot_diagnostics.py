"""Snapshot diagnostics must preserve faults without synchronous ROS logging."""
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
pytest.importorskip("rclpy")
from robot_aplus_rl import ros_policy_inputs as module


def snapshot_fixture(monkeypatch, delay, clock_fault=False):
    clock=[10.0]
    monkeypatch.setattr(module,"monotonic",lambda:clock[0])
    trace=Mock()
    monkeypatch.setattr(module,"trace_event",trace)
    def sample():
        clock[0]+=delay
        return None,False
    node=SimpleNamespace(count_publishers=Mock(return_value=1),
                         get_logger=Mock(side_effect=AssertionError("blocking logger reached")))
    inputs=SimpleNamespace(
        _apply_gazebo_clock_events=lambda:True,
        _apply_localization_probe_events=lambda:None,_sample=sample,
        _node=node,_monitor_gazebo_clock=False,_gazebo=None,
        _sim_time=1.,_sim_time_ns=1_000_000_000,
        _clock_advanced_at=10.,_clock_recovery_pending=clock_fault,
        _reset_status_seen=False,_clock_epoch=2,_epoch_started_at=9.,
        _localization_assisted=False,
    )
    result=module.RosPolicyInputs.snapshot(inputs)
    return node,trace,result


@pytest.mark.parametrize("delay",[0.0,0.150])
def test_snapshot_health_never_invokes_blocking_ros_logger(monkeypatch,delay):
    node,trace,result=snapshot_fixture(monkeypatch,delay)
    node.get_logger.assert_not_called()
    assert result.inputs is None
    assert not result.has_tf
    assert result.clock_publisher_count==1
    if delay:
        assert trace.call_args.args==("input_snapshot_health",)
        assert trace.call_args.kwargs["sample_tf_ms"]==pytest.approx(150.)
        assert trace.call_args.kwargs["epoch"]==2
    else:trace.assert_not_called()


def test_snapshot_diagnostic_does_not_clear_an_existing_clock_fault(monkeypatch):
    node,trace,result=snapshot_fixture(monkeypatch,.150,clock_fault=True)
    assert result.has_clock_rewound
    assert result.clock_epoch==2
    assert result.inputs is None
    node.get_logger.assert_not_called()
