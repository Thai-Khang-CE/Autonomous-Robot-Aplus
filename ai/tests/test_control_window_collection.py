"""Exercise bounded collection deferral, rejection and safe restoration."""
import json
import os
from pathlib import Path
import subprocess
import sys
import textwrap
import pytest

from robot_aplus_rl.control_window_collection import ControlWindowCollection


class Collector:
    def __init__(self):
        self.callbacks = []
        self.enabled = True
        self.collect_calls = []

    def isenabled(self):
        return self.enabled

    def disable(self):
        self.enabled = False

    def enable(self):
        self.enabled = True

    def collect(self, generation):
        self.collect_calls.append(generation)
        for callback in list(self.callbacks):
            callback("start", {"generation": generation})
        for callback in list(self.callbacks):
            callback("stop", {"generation": generation})
        return 2


def make():
    collector = Collector()
    state = {"time": 100, "rss": 100}
    window = ControlWindowCollection(
        collector=collector, clock=lambda: state["time"], rss=lambda: state["rss"],
        max_duration_ns=1000, max_peak_rss_bytes=1000, max_peak_growth_bytes=200,
    )
    return window, collector, state


def test_preparation_is_disarmed_and_restoration_is_inactive():
    window, collector, state = make()
    window.begin_disarmed(controls_disarmed=True)
    assert collector.collect_calls == [2]
    assert not collector.isenabled()
    window.require_healthy()
    window.finish(controls_inactive=True)
    assert collector.collect_calls == [2, 2]
    assert collector.isenabled() and not collector.callbacks
    assert window.record()["deferred_collection_count"] == 0


def test_active_control_does_not_allow_restoration_or_collection():
    window, collector, state = make()
    window.begin_disarmed(controls_disarmed=True)
    with pytest.raises(RuntimeError, match="shutdown"):
        window.finish(controls_inactive=False)
    assert not collector.enabled and collector.collect_calls == [2]
    # After verified shutdown, the sticky violation is reported after restoring.
    with pytest.raises(RuntimeError, match="shutdown"):
        window.finish(controls_inactive=True)
    assert collector.enabled and window.restored and not collector.callbacks


@pytest.mark.parametrize("change,reason", [
    ({"time": 1100}, "duration"), ({"time": 99}, "clock"),
    ({"rss": 1000}, "absolute"), ({"rss": 300}, "growth"), ({"rss": 99}, "invalid"),
])
def test_expired_window_or_memory_failure_cannot_be_cleared_by_another_check(change, reason):
    window, collector, state = make()
    window.begin_disarmed(controls_disarmed=True)
    state.update(change)
    with pytest.raises(RuntimeError, match=reason):
        window.require_healthy()
    state.update(time=101, rss=100)
    with pytest.raises(RuntimeError):
        window.require_healthy()
    with pytest.raises(RuntimeError):
        window.finish(controls_inactive=True)
    assert collector.enabled and window.restored


@pytest.mark.parametrize("kind", ["manual_collection", "external_enable"])
def test_unexpected_collection_or_reenable_fails_closed(kind):
    window, collector, state = make()
    window.begin_disarmed(controls_disarmed=True)
    if kind == "manual_collection":
        collector.collect(2)
    else:
        collector.enable()
    with pytest.raises(RuntimeError, match="inside control window"):
        window.require_healthy()
    with pytest.raises(RuntimeError):
        window.finish(controls_inactive=True)
    assert collector.enabled and not collector.callbacks


def test_in_progress_collection_is_not_reentered():
    window, collector, state = make()
    window._collecting = 1
    with pytest.raises(RuntimeError, match="in progress"):
        window.begin_disarmed(controls_disarmed=True)
    assert collector.collect_calls == [] and collector.enabled
    window._collecting = 0
    window.finish(controls_inactive=True)
    assert not collector.callbacks


def test_existing_gc_policy_is_not_silently_replaced():
    window, collector, state = make()
    collector.disable()
    with pytest.raises(RuntimeError, match="pre-existing"):
        window.begin_disarmed(controls_disarmed=True)
    window.finish(controls_inactive=True)
    assert not collector.enabled and not collector.callbacks


def test_arming_state_and_reentry_rejected():
    window, collector, state = make()
    with pytest.raises(RuntimeError, match="disarmed"):
        window.begin_disarmed(controls_disarmed=False)
    window.finish(controls_inactive=True)
    assert collector.enabled
    window, collector, state = make()
    window.begin_disarmed(controls_disarmed=True)
    with pytest.raises(RuntimeError, match="disarmed"):
        window.begin_disarmed(controls_disarmed=True)
    with pytest.raises(RuntimeError):
        window.finish(controls_inactive=True)
    assert collector.enabled


def test_resource_read_failure_still_restores_collector():
    window, collector, state = make()
    window.begin_disarmed(controls_disarmed=True)
    def failed_read():
        raise OSError("injected resource syscall failure")
    window._rss = failed_read
    # finish must restore even if the final health sample itself raises.
    with pytest.raises(OSError):
        window.finish(controls_inactive=True)
    assert collector.enabled and window.restored and not collector.callbacks


def test_unexpected_events_have_bounded_retention():
    window, collector, state = make()
    window.begin_disarmed(controls_disarmed=True)
    for index in range(20):
        collector.collect(2)
    assert len(window.record()["collection_events"]) == 8
    assert window.record()["collection_events_evicted"] == 32
    with pytest.raises(RuntimeError):
        window.finish(controls_inactive=True)


def test_actual_cyclic_objects_are_deferred_and_reclaimed_in_isolated_process():
    code = textwrap.dedent("""
        import gc, json, weakref
        from robot_aplus_rl.control_window_collection import ControlWindowCollection
        class Cycle:
            pass
        old = gc.get_threshold()
        window = ControlWindowCollection()
        try:
            window.begin_disarmed(controls_disarmed=True)
            gc.set_threshold(10, 5, 5)
            references = []
            for _ in range(20000):
                value = Cycle()
                value.peer = value
                references.append(weakref.ref(value))
            del value
            window.require_healthy()
            assert not gc.isenabled()
            assert all(item() is not None for item in references)
            window.finish(controls_inactive=True)
            assert gc.isenabled()
            assert all(item() is None for item in references)
            record = window.record()
            assert record["deferred_collection_count"] == 0
            assert record["restoration"]["controls_inactive"] is True
            print(json.dumps(record))
        finally:
            gc.set_threshold(*old)
            if not window.restored:
                window.finish(controls_inactive=True)
    """)
    result = subprocess.run([sys.executable, "-c", code], env=os.environ.copy(),
                            capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stderr
    data = json.loads(result.stdout)
    assert data["restored"] and data["check_count"] >= 2
