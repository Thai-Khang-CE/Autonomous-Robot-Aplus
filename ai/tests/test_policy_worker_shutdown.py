from types import SimpleNamespace
from unittest.mock import Mock
import sys
import pytest
pytest.importorskip('rclpy')
from robot_aplus_rl import ros_policy_worker as runtime

@pytest.fixture
def worker(monkeypatch):
    node=SimpleNamespace(_inputs=SimpleNamespace(close=Mock()),destroy_node=Mock())
    monkeypatch.setattr(runtime,'PolicyWorkerNode',Mock(return_value=node))
    monkeypatch.setattr(runtime.PolicyRuntime,'load',Mock())
    monkeypatch.setattr(sys,'argv',['worker','--algorithm','sac','--checkpoint','unused','--expected-sha256','unused'])
    monkeypatch.setattr(runtime,'spin_until_stopped',Mock())
    monkeypatch.setattr(runtime,'trace_close',Mock())
    for name in ('init','try_shutdown'):
        monkeypatch.setattr(runtime.rclpy,name,Mock())
    return node

def test_expected_sigint_exits_cleanly(worker):
    runtime.spin_until_stopped.side_effect=KeyboardInterrupt
    runtime.main()
    worker._inputs.close.assert_called_once()
    worker.destroy_node.assert_called_once()
    runtime.trace_close.assert_called_once()
    runtime.rclpy.try_shutdown.assert_called_once()

def test_unexpected_take_error_propagates(worker):
    runtime.spin_until_stopped.side_effect=RuntimeError('subscription take failure')
    with pytest.raises(RuntimeError,match='subscription take failure'):
        runtime.main()
    worker.destroy_node.assert_called_once()
    runtime.trace_close.assert_called_once()
    runtime.rclpy.try_shutdown.assert_called_once()

def test_close_failure_still_destroys_node(worker):
    worker._inputs.close.side_effect=RuntimeError('close failure')
    with pytest.raises(RuntimeError,match='close failure'):
        runtime.main()
    worker.destroy_node.assert_called_once()
    runtime.trace_close.assert_called_once()
    runtime.rclpy.try_shutdown.assert_called_once()
