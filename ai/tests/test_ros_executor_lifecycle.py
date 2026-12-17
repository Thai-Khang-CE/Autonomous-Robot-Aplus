from types import SimpleNamespace
from unittest.mock import Mock
import threading

import pytest

from robot_aplus_rl.ros_executor_lifecycle import ObserverExecutorThread


def test_shutdown_waits_for_callback_completion_before_destroying_executor():
    entered = threading.Event()
    release = threading.Event()
    executor = SimpleNamespace(context=SimpleNamespace(ok=lambda: True))
    def spin_once(*, timeout_sec):
        entered.set()
        assert release.wait(3)
    executor.spin_once = spin_once
    worker = ObserverExecutorThread(executor)
    executor.shutdown = Mock(side_effect=lambda **kwargs: not worker.is_alive())
    worker.start()
    try:
        assert entered.wait(3)
        with pytest.raises(RuntimeError, match="did not stop before shutdown"):
            worker.stop_and_shutdown(timeout_sec=0.01)
        executor.shutdown.assert_not_called()
        assert worker.is_alive()
        release.set()
        worker.stop_and_shutdown(timeout_sec=3)
        executor.shutdown.assert_called_once()
        assert not worker.is_alive()
    finally:
        release.set()
        worker.join(3)


def test_callback_failure_reaches_controller_and_does_not_resume():
    error = RuntimeError("subscription conversion fault")
    executor = SimpleNamespace(context=SimpleNamespace(ok=lambda: True),
                               spin_once=Mock(side_effect=error), shutdown=Mock(return_value=True))
    worker = ObserverExecutorThread(executor)
    worker.start()
    worker.join(3)
    assert not worker.is_alive()
    with pytest.raises(RuntimeError, match="callback failed") as caught:
        worker.require_healthy()
    assert caught.value.__cause__ is error
    with pytest.raises(RuntimeError, match="callback failed") as caught:
        worker.stop_and_shutdown()
    assert caught.value.__cause__ is error
    executor.spin_once.assert_called_once()
    executor.shutdown.assert_called_once()
    assert "subscription conversion fault" in worker.lifecycle_record()["failure_traceback"]


def test_failed_executor_shutdown_is_not_accepted():
    executor = SimpleNamespace(context=SimpleNamespace(ok=lambda: False),
                               spin_once=Mock(), shutdown=Mock(return_value=False))
    worker = ObserverExecutorThread(executor)
    worker.start()
    worker.join(3)
    with pytest.raises(RuntimeError, match="shutdown did not complete"):
        worker.stop_and_shutdown()
    executor.spin_once.assert_not_called()


def test_unexpected_clean_exit_rejects_readiness():
    executor = SimpleNamespace(context=SimpleNamespace(ok=lambda: False),
                               spin_once=Mock(), shutdown=Mock(return_value=True))
    worker = ObserverExecutorThread(executor)
    worker.start()
    worker.join(3)
    with pytest.raises(RuntimeError, match="stopped unexpectedly"):
        worker.require_healthy()
    worker.stop_and_shutdown()
    record = worker.lifecycle_record()
    assert record["started_ns"] <= record["stopped_ns"]
    assert record["has_stop_request"] and not record["thread_alive"]
    assert record["failure_type"] is None
