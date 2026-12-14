"""Preserve causal localization faults without changing fail-closed recovery."""
from types import SimpleNamespace

import pytest
pytest.importorskip('rclpy')

from robot_aplus_rl import ros_policy_inputs as module
from robot_aplus_rl.localization_monitor import LocalizationMonitorFault


def monitor_inputs(error):
    value = module.RosPolicyInputs.__new__(module.RosPolicyInputs)
    value._localization_assisted = True
    value._localization_restart_required = False
    value._clock_epoch = 3
    value._localization_subscription_status = dict(event='monitor_heartbeat',monotonic_ns=9_000_000_000,
                                                  sequence=17,pid=42)

    def events():
        raise error

    value._localization_probe = SimpleNamespace(events=events,process=SimpleNamespace(pid=42))
    return value


@pytest.mark.parametrize('error',[
    LocalizationMonitorFault('localization monitor heartbeat stale'),
    ValueError('invalid native pose field'),
    TypeError('invalid transform shape'),
    KeyError('pid'),
])
def test_origin_is_recorded_before_session_boundary_can_mask_it(monkeypatch,error):
    value = monitor_inputs(error)
    observations = []
    monkeypatch.setattr(module,'monotonic',lambda:10.0)
    monkeypatch.setattr(module,'trace_event',lambda event,**fields:observations.append(
        (event,fields,value._localization_restart_required)))
    value._apply_localization_probe_events()
    assert value._localization_restart_required
    assert value._localization_reason == 'localization_monitor_fault:'+str(error)
    event,fields,is_latched = observations[0]
    assert event == 'localization_monitor_fault_latched' and is_latched
    assert fields['has_prior_restart_requirement'] is False
    assert fields['error'] == str(error)
    assert fields['exception_type'] == type(error).__name__
    assert fields['evaluated_at'] == 10.0 and fields['epoch'] == 3
    assert fields['monitor_pid'] == 42
    assert fields['last_monitor_status']['sequence'] == 17


def test_same_latched_cause_is_not_relogged_after_generic_reason_overwrite(monkeypatch):
    value = monitor_inputs(LocalizationMonitorFault('localization monitor heartbeat stale'))
    events = []
    monkeypatch.setattr(module,'trace_event',lambda event,**fields:events.append((event,fields)))
    value._apply_localization_probe_events()
    value._localization_reason = 'localization_boundary_requires_new_session'
    value._apply_localization_probe_events()
    assert len(events) == 1 and value._localization_restart_required
    value._clock_epoch += 1
    value._apply_localization_probe_events()
    assert len(events) == 2 and events[-1][1]['epoch'] == 4


def test_fresh_events_do_not_clear_a_latched_session_fault(monkeypatch):
    value = monitor_inputs(LocalizationMonitorFault('localization monitor heartbeat stale'))
    monkeypatch.setattr(module,'trace_event',lambda *args,**kwargs:None)
    value._apply_localization_probe_events()
    value._localization_probe.events = lambda:[]
    value._apply_localization_probe_events()
    assert value._localization_restart_required


def test_missing_monitor_is_recorded_and_still_requires_new_session(monkeypatch):
    value = monitor_inputs(RuntimeError('unused'))
    value._localization_probe = None
    events = []
    monkeypatch.setattr(module,'trace_event',lambda event,**fields:events.append(fields))
    value._apply_localization_probe_events()
    assert value._localization_restart_required
    assert events[0]['error'] == 'localization monitor is missing'
    assert events[0]['monitor_pid'] is None


def test_healthy_monitor_does_not_add_a_fault_or_latch(monkeypatch):
    value = monitor_inputs(RuntimeError('unused'))
    value._localization_probe.events = lambda:[]
    events = []
    monkeypatch.setattr(module,'trace_event',lambda *args,**kwargs:events.append(args))
    value._apply_localization_probe_events()
    assert not value._localization_restart_required and not events


def test_diagnostic_failure_cannot_prevent_the_fault_latch(monkeypatch):
    value = monitor_inputs(LocalizationMonitorFault('localization monitor heartbeat stale'))

    def trace(*args,**kwargs):
        raise RuntimeError('diagnostic failure')

    monkeypatch.setattr(module,'trace_event',trace)
    with pytest.raises(RuntimeError,match='diagnostic failure'):
        value._apply_localization_probe_events()
    assert value._localization_restart_required
    assert value._localization_reason == 'localization_monitor_fault:localization monitor heartbeat stale'


def test_monitor_enqueues_validated_sample_before_diagnostic(monkeypatch):
    from collections import deque
    import json
    from threading import Lock

    from robot_aplus_rl import localization_monitor as monitor

    reader = monitor.LocalizationInputMonitor.__new__(monitor.LocalizationInputMonitor)
    sample = {
        "pid": 42, "boot_id": "boot", "clock": "CLOCK_MONOTONIC",
        "sequence": 1, "monotonic_ns": 100, "event": "map_odom_transform",
    }
    reader.process = SimpleNamespace(pid=42, stdout=[json.dumps(sample)])
    reader._boot_id = "boot"
    reader._sequence = 0
    reader._is_stopping = True
    reader._pending = deque()
    reader._lock = Lock()
    observed = []

    def trace(event, **fields):
        observed.append((event, fields["source"], list(reader._pending)))

    monkeypatch.setattr(monitor, "trace_event", trace)
    reader._read()
    assert observed == [("localization_input_record", sample, [sample])]
