from types import SimpleNamespace
from unittest.mock import Mock, patch
import json

from robot_aplus_rl.ros_policy_worker import PolicyWorkerNode


def test_readiness_diagnostic_does_not_infer_publish_or_arm():
    node=object.__new__(PolicyWorkerNode)
    node._inputs=Mock()
    node._adapter=Mock()
    node._publisher=Mock()
    node._inputs.snapshot.return_value=SimpleNamespace(clock_epoch=4,
        inputs=None,sim_time=1.0,clock_advanced_at=1.0,
        has_clock_rewound=False,clock_publisher_count=1,
        ros_clock_publisher_count=1,gazebo_clock_publisher_count=1,
        is_localization_required=True,has_valid_localization=False,
        localization_reason="localization_missing")
    node._inputs.localization_subscription_readiness.return_value={
        "has_matched_subscriptions":True,"observed_pose_publisher_gid":"amcl-gid",
        "diagnostic_only_not_arm_authorization":True}
    node._inputs.localization_measurement_readiness.return_value={
        "valid":False,"epoch":4,"reason":"localization_missing"}
    node._inputs.input_delivery_readiness.return_value={
        "scan_received_monotonic_s":None,
        "scan_source_sim_time_s":None,
        "odometry_received_monotonic_s":None,
        "odometry_source_sim_time_s":None,
        "goal_received_monotonic_s":None,
        "goal_source_sim_time_s":None,
        "goal_frame_id":None,
        "diagnostic_only_not_arm_authorization":True,
    }
    node._limits=SimpleNamespace(max_sample_age=.300)
    response=node._input_readiness(None,SimpleNamespace())
    status=json.loads(response.message)
    assert not response.success
    assert not status["ready"]
    assert "worker_inputs_unavailable" in status["failures"]
    assert "worker_localization_invalid" in status["failures"]
    assert not status["has_valid_localization"]
    assert status["diagnostic_only_not_arm_authorization"]
    assert status["input_delivery"]["diagnostic_only_not_arm_authorization"]
    assert status["worker_epoch"]==4
    node._adapter.tick.assert_not_called()
    node._publisher.publish.assert_not_called()


def test_deferred_input_activation_is_one_shot_and_not_an_arm_request():
    node=object.__new__(PolicyWorkerNode)
    node._defer_policy_input_session=True
    node._input_activation_requested=False
    node._input_activation_started=False
    node._inputs=None
    with patch("robot_aplus_rl.ros_policy_worker.trace_event"):
        first=SimpleNamespace()
        node._activate_inputs(None,first)
        assert first.success
        assert json.loads(first.message)=={
            "accepted":True,"input_session_active":False}
        assert node._input_activation_requested
        second=SimpleNamespace()
        node._activate_inputs(None,second)
    assert not second.success
    assert json.loads(second.message)["reason"]=="activation_is_one_shot"
    assert node._inputs is None


def test_deferred_worker_publishes_nothing_before_and_during_input_activation():
    node=object.__new__(PolicyWorkerNode)
    node._inputs=None
    node._input_activation_requested=False
    node._input_activation_started=False
    node._input_activation_error=None
    node._config_dt=.033
    node._activation_timer=Mock()
    node.create_timer=Mock()
    node._adapter=Mock()
    node._publisher=Mock()
    with patch("robot_aplus_rl.ros_policy_worker.RosPolicyInputs") as inputs_factory, \
            patch("robot_aplus_rl.ros_policy_worker.trace_event"):
        node._activate_deferred_input_session()
        inputs_factory.assert_not_called()
        node._input_activation_requested=True
        node._activate_deferred_input_session()
    inputs_factory.assert_called_once_with(node,monitor_gazebo_clock=True)
    assert node._inputs is inputs_factory.return_value
    assert node._input_activation_started
    node._activation_timer.cancel.assert_called_once_with()
    node.create_timer.assert_called_once()
    assert node._timer is node.create_timer.return_value
    node._adapter.tick.assert_not_called()
    node._publisher.publish.assert_not_called()


def test_deferred_input_session_initialization_failure_is_not_retried():
    node=object.__new__(PolicyWorkerNode)
    node._inputs=None
    node._input_activation_requested=True
    node._input_activation_started=False
    node._input_activation_error=None
    node._activation_timer=Mock()
    node.create_timer=Mock()
    node._adapter=Mock()
    node._publisher=Mock()
    with patch("robot_aplus_rl.ros_policy_worker.RosPolicyInputs",
               side_effect=RuntimeError("init failed")) as inputs_factory, \
            patch("robot_aplus_rl.ros_policy_worker.trace_event"):
        node._activate_deferred_input_session()
        node._activate_deferred_input_session()
    inputs_factory.assert_called_once()
    assert node._input_activation_error=="RuntimeError: init failed"
    node._activation_timer.cancel.assert_called_once_with()
    node.create_timer.assert_not_called()
    node._adapter.tick.assert_not_called()
    node._publisher.publish.assert_not_called()
