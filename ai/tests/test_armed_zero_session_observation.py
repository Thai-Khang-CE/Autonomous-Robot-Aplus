"""A stationary verifier must fail when its real supervisor loses authorization."""
import json
from pathlib import Path

import pytest

from robot_aplus_rl.zero_command_session_observation import (
    ArmedZeroCommandSessionObservation, SupervisorSessionObservationError,
)


def decision(stamp=200, sequence=1, **changes):
    row=dict(event="supervisor_decision",clock="CLOCK_MONOTONIC",
             boot_id="boot",emitter_boot_id="boot",pid=10,emitter_pid=10,
             epoch=3,monotonic_ns=stamp,sequence=sequence,
             has_arm_authorization=True,has_active_arm_session=True)
    row.update(changes)
    return row


def observer(tmp_path, rows):
    path=tmp_path/"trace.jsonl"
    path.write_text("".join(json.dumps(r)+"\n" for r in rows),encoding="utf-8")
    return ArmedZeroCommandSessionObservation(
        path,boot_id="boot",supervisor_pid=10,epoch=3,
        post_arm_monotonic_ns=100,clock=lambda:10000),path


def test_fresh_explicit_session_is_observed_without_authorizing_control(tmp_path):
    monitor,_=observer(tmp_path,[decision(90,1,has_arm_authorization=False),
                                decision(200,2),decision(300,3)])
    monitor.poll()
    monitor.require_initial_evidence()
    result=monitor.snapshot()
    assert result["state"]=="active_session_evidence_observed"
    assert result["authorizes_control"] is False
    assert result["coverage"]["is_caught_up"] is True


@pytest.mark.parametrize("change,code",[
    ({"has_arm_authorization":False},"supervisor_session_lost"),
    ({"has_active_arm_session":False},"supervisor_session_lost"),
    ({"has_arm_authorization":1},"supervisor_session_lost"),
    ({"epoch":2},"trace_epoch_mismatch"),
    ({"epoch":True},"trace_epoch_mismatch"),
    ({"pid":11},"trace_identity_or_time_invalid"),
    ({"emitter_pid":11},"trace_identity_or_time_invalid"),
    ({"boot_id":"previous-boot"},"trace_identity_or_time_invalid"),
    ({"clock":"ROS_TIME"},"trace_identity_or_time_invalid"),
    ({"monotonic_ns":10001},"trace_identity_or_time_invalid"),
    ({"sequence":4},"decision_sequence_discontinuity"),
    ({"monotonic_ns":199},"regressive_event_time"),
])
def test_invalid_post_arm_evidence_fails_closed(tmp_path,change,code):
    invalid=decision(300,2)
    invalid.update(change)
    monitor,_=observer(tmp_path,[decision(),invalid])
    with pytest.raises(SupervisorSessionObservationError):
        monitor.poll()
    assert monitor.snapshot()["failure"]["code"]==code


@pytest.mark.parametrize("name",[
    "supervisor_session_invalidated","arm_transition","stop_request_detected",
    "supervisor_shutdown","localization_monitor_fault_latched",
    "scheduled_simulation_stop_latched",
])
def test_unexpected_transition_during_zero_window_is_not_a_pass(tmp_path,name):
    monitor,_=observer(tmp_path,[decision(),decision(300,2,event=name)])
    with pytest.raises(SupervisorSessionObservationError):
        monitor.poll()
    assert monitor.snapshot()["failure"]["code"]=="unexpected_session_transition"


def test_old_data_cannot_prove_a_new_session(tmp_path):
    monitor,_=observer(tmp_path,[decision(90)])
    monitor.poll()
    with pytest.raises(SupervisorSessionObservationError):
        monitor.require_initial_evidence()
    assert monitor.snapshot()["failure"]["code"]=="missing_initial_session_evidence"


def test_pre_arm_record_replayed_after_active_evidence_is_rejected(tmp_path):
    monitor,_=observer(tmp_path,[decision(),decision(90,2)])
    with pytest.raises(SupervisorSessionObservationError):
        monitor.poll()
    assert monitor.snapshot()["failure"]["code"]=="regressive_event_time"


def test_partial_late_record_is_pending_then_rejected_on_append(tmp_path):
    monitor,path=observer(tmp_path,[decision()])
    monitor.poll()
    monitor.require_initial_evidence()
    late=json.dumps(decision(300,2,has_arm_authorization=False))
    with path.open("a",encoding="utf-8") as stream:
        stream.write(late[:-1])
    monitor.poll()
    assert monitor.snapshot()["coverage"]["has_partial_line"] is True
    with path.open("a",encoding="utf-8") as stream:
        stream.write("}\n")
    with pytest.raises(SupervisorSessionObservationError):
        monitor.poll()


def test_trace_replacement_cannot_supply_an_authorization(tmp_path):
    monitor,path=observer(tmp_path,[decision()])
    monitor.poll()
    replacement=tmp_path/"replacement"
    replacement.write_text(json.dumps(decision(300,2))+"\n",encoding="utf-8")
    replacement.replace(path)
    with pytest.raises(SupervisorSessionObservationError):
        monitor.poll()
    assert monitor.snapshot()["failure"]["code"]=="trace_replaced"


@pytest.mark.parametrize("change",[
    {"supervisor_pid":True},{"epoch":-1},{"post_arm_monotonic_ns":0},{"boot_id":""},
])
def test_missing_arm_identity_is_rejected(tmp_path,change):
    args=dict(boot_id="boot",supervisor_pid=10,epoch=3,post_arm_monotonic_ns=100)
    args.update(change)
    with pytest.raises(ValueError):
        ArmedZeroCommandSessionObservation(tmp_path/"trace",**args)
