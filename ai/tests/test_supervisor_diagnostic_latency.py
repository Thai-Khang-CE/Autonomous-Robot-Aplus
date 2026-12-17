"""Fault injection for diagnostics on the leased supervisor control path."""
from types import SimpleNamespace, MethodType
from unittest.mock import Mock

import pytest
pytest.importorskip("rclpy")
from robot_aplus_rl import ros_command_supervisor as runtime
from robot_aplus_rl.offline_control import Velocity
from robot_aplus_rl.command_supervisor import StopReason


def make_tick(monkeypatch, diagnostic_delay_s=0.0):
    clock = [10.0]
    events = []
    def trace(event, **fields):
        events.append((event, fields))
        if event == "supervisor_health":
            clock[0] += diagnostic_delay_s
    monkeypatch.setattr(runtime, "monotonic", lambda: clock[0])
    monkeypatch.setattr(runtime, "trace_event", trace)
    feedback = SimpleNamespace(
        clock_epoch=0, epoch_started_at=9.0, sim_time=1.0,
        inputs=None, has_tf=True, is_localization_required=False,
        has_valid_localization=True, localization_reason=None,
        clock_publisher_count=1, ros_clock_publisher_count=1,
        gazebo_clock_publisher_count=1,
    )
    reason = StopReason.DOWNSTREAM_STOP if diagnostic_delay_s else StopReason.DISARMED
    stopped = SimpleNamespace(reason=reason, velocity=Velocity())
    safety = SimpleNamespace(
        tick=Mock(return_value=stopped), downstream_stop=Mock(return_value=stopped),
        has_arm_authorization=False,
    )
    node = SimpleNamespace(
        _last_tick_started_at=9.8, _tick_sequence=0, _last_clock_epoch=0,
        _inputs=SimpleNamespace(snapshot=lambda: feedback), _candidate=None,
        _downstream_state="zero_only", _downstream_status_valid=True,
        _downstream_at=10.0, _downstream_wheel_targets_zero=True,
        _supervisor_session_active=False, _awaiting_downstream_lease=False,
        _safety=safety, _last_reason=reason, _publish=Mock(),
        _clear_arm_session=Mock(), _has_exclusive_route=Mock(return_value=True),
        count_publishers=Mock(return_value=1),
        get_logger=Mock(side_effect=AssertionError("synchronous ROS logger reached")),
    )
    node._measure_operation=lambda name, operation, *args, **kwargs: operation(*args, **kwargs)
    node._downstream_ready=MethodType(runtime.CommandSupervisorNode._downstream_ready, node)
    return node, clock, events


def test_health_diagnostic_does_not_call_synchronous_ros_logger(monkeypatch):
    node, clock, events=make_tick(monkeypatch)
    runtime.CommandSupervisorNode._tick(node)
    node.get_logger.assert_not_called()
    node._safety.tick.assert_called_once()
    node._publish.assert_called_once()
    assert any(name=="supervisor_health" for name,_ in events)


def test_delay_during_diagnostics_cannot_reuse_old_downstream_freshness(monkeypatch):
    node, clock, events=make_tick(monkeypatch, diagnostic_delay_s=0.350)
    runtime.CommandSupervisorNode._tick(node)
    node.get_logger.assert_not_called()
    node._safety.tick.assert_not_called()
    node._safety.downstream_stop.assert_called_once_with()
    node._clear_arm_session.assert_called_once_with()
    node._publish.assert_called_once()
    assert node._publish.call_args.args[0]==Velocity()
    assert node._candidate is None
    assert not node._supervisor_session_active
    decision=next(fields for event,fields in events if event=="supervisor_decision")
    assert decision["evaluated_at"]==pytest.approx(10.35)
    assert not decision["has_arm_authorization"]
