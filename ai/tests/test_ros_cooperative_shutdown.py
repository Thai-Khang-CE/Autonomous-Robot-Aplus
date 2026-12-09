from unittest.mock import Mock
import signal
import pytest
pytest.importorskip('rclpy')
from robot_aplus_rl import ros_shutdown as runtime


def test_signal_during_spin_does_not_raise_and_handlers_restore(monkeypatch):
    previous={sig:signal.getsignal(sig) for sig in (signal.SIGINT,signal.SIGTERM)}
    monkeypatch.setattr(runtime.rclpy,'ok',lambda:True)
    completed=[]
    def spin(node,timeout_sec):
        signal.getsignal(signal.SIGINT)(signal.SIGINT,None)
        completed.append('native_call_completed')
    monkeypatch.setattr(runtime.rclpy,'spin_once',spin)
    runtime.spin_until_stopped(object())
    assert completed==['native_call_completed']
    assert all(signal.getsignal(sig)==handler for sig,handler in previous.items())


def test_runtime_error_is_not_suppressed(monkeypatch):
    previous=signal.getsignal(signal.SIGINT)
    monkeypatch.setattr(runtime.rclpy,'ok',lambda:True)
    monkeypatch.setattr(runtime.rclpy,'spin_once',Mock(side_effect=RuntimeError('take failed')))
    with pytest.raises(RuntimeError) as exc:
        runtime.spin_until_stopped(object())
    assert str(exc.value)=='take failed'
    assert signal.getsignal(signal.SIGINT)==previous
