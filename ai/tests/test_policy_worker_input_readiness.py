from types import SimpleNamespace

import pytest

from robot_aplus_rl.offline_control import OfflineInputs, SensorStamp
from robot_aplus_rl.ros_policy_worker import assess_input_readiness
from robot_aplus_rl.policy_trace import (
    worker_input_bootstrap_ready, worker_input_session_crossed_boundary,
    worker_readiness_epoch_matches,
)


def _readiness_inputs(*, scan_received=9.9, odometry_received=9.9):
    return OfflineInputs(
        scan=SimpleNamespace(),
        scan_stamp=SensorStamp(sim_time=9.8, received_at=scan_received),
        pose=SimpleNamespace(),
        pose_stamp=SensorStamp(sim_time=9.8, received_at=odometry_received),
        goal=SimpleNamespace(),
    )


def _feedback(*, inputs=None, epoch=0, localized=True, reason="valid"):
    return SimpleNamespace(
        inputs=_readiness_inputs() if inputs is None else inputs,
        sim_time=9.9,
        clock_advanced_at=9.95,
        has_tf=True,
        has_clock_rewound=False,
        clock_epoch=epoch,
        clock_publisher_count=1,
        ros_clock_publisher_count=1,
        gazebo_clock_publisher_count=1,
        is_localization_required=True,
        has_valid_localization=localized,
        localization_reason=reason,
    )


def _subscriptions(gid="amcl-pose-gid"):
    return {
        "has_matched_subscriptions": True,
        "observed_pose_publisher_gid": gid,
        "diagnostic_only_not_arm_authorization": True,
    }


def _measurement(*, epoch=0, map_received_ns=9_900_000_000,
                 pose_received_ns=9_900_000_000, valid=True,
                 pose_gid="amcl-pose-gid"):
    return {
        "valid": valid,
        "epoch": epoch,
        "reason": "valid" if valid else "localization_missing",
        "current_sim_ns": 9_900_000_000,
        "map_transform_scan_sim_ns": 9_800_000_000,
        "amcl_pose_source_sim_ns": 9_800_000_000,
        "scan_source_sim_ns": 9_800_000_000,
        "map_transform_received_monotonic_ns": map_received_ns,
        "amcl_pose_received_monotonic_ns": pose_received_ns,
        "map_transform_publisher_gid": "amcl-tf-gid",
        "amcl_pose_publisher_gid": pose_gid,
    }


def _assess(feedback=None, subscriptions=None, measurement=None):
    return assess_input_readiness(
        feedback or _feedback(),
        _subscriptions() if subscriptions is None else subscriptions,
        _measurement() if measurement is None else measurement,
        now_monotonic_s=10.0,
        max_age_s=0.300,
    )


def test_fresh_worker_sensors_and_same_epoch_localization_are_ready():
    status = _assess()

    assert status["ready"]
    assert status["failures"] == []
    assert status["worker_epoch"] == 0
    assert status["has_valid_inputs"]
    assert status["has_valid_localization"]
    assert status["diagnostic_only_not_arm_authorization"]


def test_subscription_match_without_valid_localization_is_not_ready():
    status = _assess(feedback=_feedback(localized=False, reason="localization_missing"))

    assert not status["ready"]
    assert "worker_localization_invalid" in status["failures"]

    missing_inputs = _feedback()
    missing_inputs.inputs = None
    status = _assess(feedback=missing_inputs)
    assert not status["ready"]
    assert "worker_inputs_unavailable" in status["failures"]


@pytest.mark.parametrize(
    "measurement, expected_failure",
    [
        (_measurement(epoch=1), "worker_localization_epoch_mismatch"),
        (_measurement(map_received_ns=9_699_000_000), "worker_map_transform_stale_or_future"),
        (_measurement(pose_received_ns=9_699_000_000), "worker_amcl_pose_stale_or_future"),
        (_measurement(map_received_ns="malformed"), "worker_map_transform_receipt_invalid"),
        (_measurement(pose_gid="rogue-gid"), "worker_amcl_pose_identity_mismatch"),
    ],
)
def test_invalid_localization_measurement_fails_closed(measurement, expected_failure):
    status = _assess(measurement=measurement)

    assert not status["ready"]
    assert expected_failure in status["failures"]


def test_stale_worker_sensor_or_clock_fails_closed():
    stale_inputs = _readiness_inputs(scan_received=9.699, odometry_received=9.9)
    status = _assess(feedback=_feedback(inputs=stale_inputs))
    assert not status["ready"]
    assert "worker_scan_stale_or_future" in status["failures"]

    stale_clock = _feedback()
    stale_clock.clock_advanced_at = 9.699
    status = _assess(feedback=stale_clock)
    assert not status["ready"]
    assert "worker_clock_stale_or_future" in status["failures"]


def test_unverified_clock_topology_and_rewind_fail_closed():
    bad_clock = _feedback()
    bad_clock.gazebo_clock_publisher_count = 2
    status = _assess(feedback=bad_clock)
    assert not status["ready"]
    assert "worker_gazebo_clock_topology_unverified" in status["failures"]

    rewound = _feedback()
    rewound.has_clock_rewound = True
    status = _assess(feedback=rewound)
    assert not status["ready"]
    assert "worker_clock_recovery_pending" in status["failures"]


def test_worker_observer_and_watchdog_epochs_must_match_without_offset():
    status = {"worker_epoch": 0}
    assert worker_readiness_epoch_matches(status, 0, 0)
    assert not worker_readiness_epoch_matches(status, 1, 0)
    assert not worker_readiness_epoch_matches(status, 0, 1)
    assert not worker_readiness_epoch_matches({"worker_epoch": True}, 0, 0)
    assert not worker_readiness_epoch_matches({"worker_epoch": "0"}, 0, 0)


def test_initial_clock_recovery_pending_is_not_a_session_boundary():
    status = {
        "has_clock_rewound": True,
        "worker_epoch": 0,
        "failures": [
            "worker_clock_recovery_pending",
            "worker_clock_topology_unverified",
            "worker_localization_invalid",
        ],
        "localization_reason": "localization_missing",
    }

    assert not worker_input_session_crossed_boundary(status)


def test_explicit_epoch_or_localization_boundary_is_detected():
    assert worker_input_session_crossed_boundary({
        "failures": ["worker_localization_epoch_mismatch"]
    })
    assert worker_input_session_crossed_boundary({
        "localization_reason": "localization_epoch_requires_new_session"
    })
    assert worker_input_session_crossed_boundary({"failures": None})


def _prelocalized_bootstrap_status():
    return {
        "input_session_active": True,
        "localization_required": True,
        "has_clock_rewound": False,
        "clock_publisher_count": 1,
        "ros_clock_publisher_count": 1,
        "gazebo_clock_publisher_count": 1,
        "worker_epoch": 0,
        "observer_epoch": 0,
        "failures": ["worker_localization_invalid"],
        "localization_reason": "localization_missing",
        "checked_monotonic_s": 9.99,
        "clock_age_s": 0.01,
        "sim_time_s": 9.9,
        "localization_subscriptions": {"has_matched_subscriptions": True},
        "input_delivery": {
            "scan_received_monotonic_s": 9.95,
            "scan_source_sim_time_s": 9.85,
            "odometry_received_monotonic_s": 9.96,
            "odometry_source_sim_time_s": 9.86,
            "goal_received_monotonic_s": 9.97,
            "goal_source_sim_time_s": 9.9,
            "goal_frame_id": "map",
            "diagnostic_only_not_arm_authorization": True,
        },
        "diagnostic_only_not_arm_authorization": True,
    }


def test_disarmed_bootstrap_accepts_observed_inputs_before_amcl_measurement():
    status = _prelocalized_bootstrap_status()

    assert worker_input_bootstrap_ready(
        status, 0, 0, now_monotonic_s=10.0, max_age_s=0.3,
    )


@pytest.mark.parametrize(
    "change",
    [
        lambda s: s["input_delivery"].update(goal_received_monotonic_s=9.6),
        lambda s: s["input_delivery"].update(goal_frame_id="odom"),
        lambda s: s["input_delivery"].update(scan_received_monotonic_s=None),
        lambda s: s["input_delivery"].update(odometry_source_sim_time_s=9.0),
        lambda s: s["localization_subscriptions"].update(has_matched_subscriptions=False),
        lambda s: s.update(gazebo_clock_publisher_count=2),
        lambda s: s.update(worker_epoch=1),
        lambda s: s.update(has_clock_rewound=True),
    ],
)
def test_disarmed_bootstrap_rejects_stale_or_unverified_input_delivery(change):
    import copy

    status = copy.deepcopy(_prelocalized_bootstrap_status())
    change(status)

    assert not worker_input_bootstrap_ready(
        status, 0, 0, now_monotonic_s=10.0, max_age_s=0.3,
    )
