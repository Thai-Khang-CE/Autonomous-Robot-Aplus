"""Offline fault injection for ROS context shutdown; no ROS/DDS operations."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
from robot_aplus_rl import ros_command_supervisor as runtime
from robot_aplus_rl.offline_control import Velocity


@pytest.fixture
def supervisor_runtime(monkeypatch):
    node = SimpleNamespace(_candidate=object(), _safety=Mock(), _inputs=SimpleNamespace(close=Mock()),
                           _publish=Mock(), destroy_node=Mock())
    constructor = Mock(return_value=node)
    monkeypatch.setattr(runtime, 'CommandSupervisorNode', constructor)
    monkeypatch.setattr(runtime, 'spin_until_stopped', Mock())
    for name in ('init', 'try_shutdown'):
        monkeypatch.setattr(runtime.rclpy, name, Mock())
    monkeypatch.setattr(runtime.rclpy, 'ok', Mock(return_value=True))
    monkeypatch.setattr(runtime, 'trace_event', Mock())
    monkeypatch.setattr(runtime, 'trace_close', Mock())
    return SimpleNamespace(node=node, constructor=constructor)


def test_sigint_context_race_does_not_publish_after_interruption(supervisor_runtime):
    node = supervisor_runtime.node
    runtime.spin_until_stopped.side_effect = KeyboardInterrupt
    # Reproduces the real check-then-use race: ok() is true, ROS operation is invalid.
    node._publish.side_effect = RuntimeError('node context became invalid')
    runtime.main()
    node._publish.assert_not_called()
    assert node._candidate is None
    node._safety.emergency_stop.assert_called_once_with()
    node._inputs.close.assert_called_once_with()
    node.destroy_node.assert_called_once_with()
    runtime.trace_close.assert_called_once_with()
    runtime.rclpy.try_shutdown.assert_called_once_with()


def test_unexpected_executor_failure_is_propagated_after_finalization(supervisor_runtime):
    node = supervisor_runtime.node
    runtime.spin_until_stopped.side_effect = RuntimeError('executor failed')
    with pytest.raises(RuntimeError) as caught:
        runtime.main()
    assert str(caught.value) == 'executor failed'
    assert node._candidate is None
    node._safety.emergency_stop.assert_called_once_with()
    node._publish.assert_called_once_with(Velocity())
    node._inputs.close.assert_called_once_with()
    node.destroy_node.assert_called_once_with()
    runtime.trace_close.assert_called_once_with()
    runtime.rclpy.try_shutdown.assert_called_once_with()


def test_cleanup_publish_failure_does_not_skip_writer_or_node_cleanup(supervisor_runtime):
    node = supervisor_runtime.node
    node._publish.side_effect = RuntimeError('cleanup publisher failed')
    with pytest.raises(RuntimeError) as caught:
        runtime.main()
    assert str(caught.value) == 'cleanup publisher failed'
    node._inputs.close.assert_called_once_with()
    node.destroy_node.assert_called_once_with()
    runtime.trace_close.assert_called_once_with()
    runtime.rclpy.try_shutdown.assert_called_once_with()


def test_input_close_failure_does_not_skip_writer_or_node_cleanup(supervisor_runtime):
    node = supervisor_runtime.node
    node._inputs.close.side_effect = RuntimeError('input close failed')
    with pytest.raises(RuntimeError) as caught:
        runtime.main()
    assert str(caught.value) == 'input close failed'
    node.destroy_node.assert_called_once_with()
    runtime.trace_close.assert_called_once_with()
    runtime.rclpy.try_shutdown.assert_called_once_with()


def test_constructor_failure_still_finalizes_trace_and_context(supervisor_runtime):
    supervisor_runtime.constructor.side_effect = RuntimeError('constructor failed')
    with pytest.raises(RuntimeError) as caught:
        runtime.main()
    assert str(caught.value) == 'constructor failed'
    runtime.trace_close.assert_called_once_with()
    runtime.rclpy.try_shutdown.assert_called_once_with()


def test_closed_context_never_publishes_during_cleanup(supervisor_runtime):
    node = supervisor_runtime.node
    runtime.rclpy.ok.return_value = False
    runtime.main()
    node._publish.assert_not_called()
    node._safety.emergency_stop.assert_called_once_with()
    runtime.trace_close.assert_called_once_with()
    node.destroy_node.assert_called_once_with()


def test_trace_finalization_error_is_not_hidden(supervisor_runtime):
    runtime.trace_close.side_effect = OSError('trace summary unavailable')
    with pytest.raises(OSError) as caught:
        runtime.main()
    assert str(caught.value) == 'trace summary unavailable'
    supervisor_runtime.node.destroy_node.assert_called_once_with()
    runtime.rclpy.try_shutdown.assert_called_once_with()
