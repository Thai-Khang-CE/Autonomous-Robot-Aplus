from collections import deque
import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped,PoseWithCovarianceStamped,TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from robot_aplus_rl import ros_policy_inputs as module
from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs
from test_map_localization import covariance


def stamp(message,value):
    message.header.stamp.sec=int(value)
    message.header.stamp.nanosec=round((value-int(value))*1e9)


def transform(x=0.,y=0.,yaw=0.):
    return SimpleNamespace(transform=SimpleNamespace(
        translation=SimpleNamespace(x=x,y=y,z=0.),
        rotation=SimpleNamespace(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))))


@pytest.fixture
def inputs(monkeypatch):
    now=[10.]
    monkeypatch.setattr(module,"monotonic",lambda:now[0])
    tf=Mock()
    def lookup(target,source,time):
        if source=="lidar_link":return transform()
        return transform(.01,.02,.04)
    tf.lookup_transform.side_effect=lookup
    monkeypatch.setattr(module,"Buffer",lambda:tf)
    monkeypatch.setattr(module,"TransformListener",lambda *_:None)
    gid=bytes(range(16));pose_gid=bytes(range(16,32))
    endpoint=SimpleNamespace(node_name="amcl",node_namespace="/",topic_type="tf2_msgs/msg/TFMessage",endpoint_gid=gid)
    pose_endpoint=SimpleNamespace(node_name="amcl",node_namespace="/",topic_type="geometry_msgs/msg/PoseWithCovarianceStamped",endpoint_gid=pose_gid)
    node=Mock()
    node.declare_parameter.side_effect=lambda name,default:SimpleNamespace(value=True if name=="amcl_goal_assistance_enabled" else default)
    node.get_publishers_info_by_topic.side_effect=lambda topic:[endpoint] if topic=="/tf" else [pose_endpoint]
    monkeypatch.setattr(RosPolicyInputs,"_start_localization_probe",lambda self:None)
    monkeypatch.setattr(RosPolicyInputs,"_apply_localization_probe_events",lambda self:None)
    value=RosPolicyInputs(node)
    value._clock_epoch=3;value._epoch_started_at=9.;value._sim_time=5.05
    value._clock_recovery_pending=False
    scan=LaserScan();stamp(scan,5.);scan.header.frame_id="lidar_link"
    scan.ranges=[3.5]*360;scan.range_min=.08;scan.range_max=10.
    scan.angle_min=-math.pi;scan.angle_max=math.pi;scan.angle_increment=2*math.pi/359
    odom=Odometry();stamp(odom,5.02);odom.header.frame_id="odom";odom.child_frame_id="base_footprint"
    odom.pose.pose.position.x=.02;odom.pose.pose.position.y=.02
    odom.pose.pose.orientation.z=math.sin(.05/2);odom.pose.pose.orientation.w=math.cos(.05/2)
    goal=PoseStamped();stamp(goal,5.);goal.header.frame_id="map"
    goal.pose.position.x=3.;goal.pose.position.y=4.;goal.pose.orientation.w=1.
    value._on_scan(scan);value._on_odom(odom);value._on_goal(goal)
    item=TransformStamped();stamp(item,6.);item.header.frame_id="map";item.child_frame_id="odom"
    item.transform.translation.x=1.;item.transform.translation.y=2.
    item.transform.rotation.z=math.sin(math.pi/4);item.transform.rotation.w=math.cos(math.pi/4)
    pose=PoseWithCovarianceStamped();stamp(pose,4.9);pose.header.frame_id="map"
    pose.pose.pose.orientation.w=1.;pose.pose.covariance=list(covariance())
    value._on_localization_tf(TFMessage(transforms=[item]),{"publisher_gid":gid})
    value._on_localization_pose(pose,{"publisher_gid":pose_gid})
    now[0]=10.11
    return SimpleNamespace(value=value,now=now,node=node,tf=tf,item=item,pose=pose,gid=gid,pose_gid=pose_gid)


def test_actual_shared_input_builder_uses_fixed_map_goal_with_valid_localization(inputs):
    value,has_tf=inputs.value._sample()
    assert has_tf and value is not None
    assert (value.goal.x,value.goal.y)==pytest.approx((2.,-2.))
    assert value.goal.frame_id==value.pose.frame_id=="odom"
    assert inputs.value._goal.pose.position.x==3. and inputs.value._goal.pose.position.y==4.
    assert inputs.value._localization_reason=="valid"


def test_localizer_stream_loss_invalidates_inputs_independently_of_worker(inputs):
    inputs.now[0]=10.31
    value,has_tf=inputs.value._sample()
    assert value is None and not has_tf
    assert inputs.value._localization_reason=="localization_stream_stale"


def test_current_receipt_cannot_authorize_old_scan_with_postdated_tf(inputs):
    stamp(inputs.item,5.1) # source scan stamp 4.1 after removing tolerance
    inputs.value._localization_transforms.clear()
    inputs.value._on_localization_tf(TFMessage(transforms=[inputs.item]),{"publisher_gid":inputs.gid})
    assert inputs.value._sample()==(None,False)
    assert inputs.value._localization_reason=="localization_measurement_stale_or_future"


def test_unauthorized_map_tf_publisher_is_rejected(inputs):
    inputs.value._on_localization_tf(TFMessage(transforms=[inputs.item]),{"publisher_gid":bytes([250]*16)})
    assert inputs.value._sample()==(None,False)


def test_unauthorized_amcl_pose_publisher_is_rejected(inputs):
    inputs.value._on_localization_pose(inputs.pose,{"publisher_gid":bytes([250]*16)})
    assert inputs.value._sample()==(None,False)


def test_duplicate_amcl_tf_endpoint_refuses_valid_looking_transform(inputs):
    ep=inputs.node.get_publishers_info_by_topic("/tf")[0]
    inputs.node.get_publishers_info_by_topic.side_effect=lambda _: [ep,ep]
    inputs.value._on_localization_tf(TFMessage(transforms=[inputs.item]),{"publisher_gid":inputs.gid})
    assert inputs.value._sample()==(None,False)


def test_epoch_reset_clears_localization_and_requires_fresh_whole_session(inputs):
    inputs.value._invalidate_epoch("test_epoch_reset")
    assert not inputs.value._localization_transforms and not inputs.value._localization_poses
    assert inputs.value._localization_restart_required
    assert inputs.value._sample()[0] is None


def test_out_of_order_amcl_transform_is_dropped_and_current_stream_recovers(inputs):
    value=inputs.value
    value._localization_transforms.clear()

    def send(stamp_s, x=1.0):
        item=TransformStamped()
        stamp(item,stamp_s)
        item.header.frame_id="map"
        item.child_frame_id="odom"
        item.transform.translation.x=x
        item.transform.translation.y=2.0
        item.transform.rotation.z=math.sin(math.pi/4)
        item.transform.rotation.w=math.cos(math.pi/4)
        value._on_localization_tf(TFMessage(transforms=[item]),{"publisher_gid":inputs.gid})

    send(6.1)  # source scan stamp 5.1 after the configured 1 s TF tolerance
    assert value._localization_transforms[-1].scan_sim_s==pytest.approx(5.1)
    send(6.066)  # delayed queued scan; do not mistake it for a clock epoch
    assert not value._localization_restart_required
    assert value._localization_transforms[-1].scan_sim_s==pytest.approx(5.1)
    send(6.134)  # current stream resumes and advances beyond the accepted stamp
    assert not value._localization_restart_required
    assert value._localization_transforms[-1].scan_sim_s==pytest.approx(5.134)


def test_large_map_correction_cannot_silently_change_action_context(inputs):
    inputs.item.transform.translation.x+=.251
    inputs.value._on_localization_tf(TFMessage(transforms=[inputs.item]),{"publisher_gid":inputs.gid})
    assert inputs.value._localization_restart_required
    assert inputs.value._sample()==(None,False)


def test_localizer_endpoint_restart_requires_new_session(inputs):
    newgid=bytes([200]*16)
    inputs.node.get_publishers_info_by_topic.side_effect=lambda _: [SimpleNamespace(
        node_name="amcl",node_namespace="/",topic_type="tf2_msgs/msg/TFMessage",endpoint_gid=newgid)]
    inputs.value._on_localization_tf(TFMessage(transforms=[inputs.item]),{"publisher_gid":newgid})
    assert inputs.value._localization_restart_required
    assert inputs.value._sample()==(None,False)


def test_invalid_covariance_does_not_reuse_cached_valid_pose(inputs):
    inputs.pose.pose.covariance=[float("nan")]*36
    inputs.value._on_localization_pose(inputs.pose,{"publisher_gid":inputs.pose_gid})
    assert inputs.value._sample()==(None,False)


def test_odometry_goal_cannot_be_misinterpreted_as_map_goal(inputs):
    inputs.value._goal.header.frame_id="odom"
    assert inputs.value._sample()==(None,False)


def test_valid_correction_reference_survives_tf_history_expiry_while_stationary(inputs):
    assert inputs.value._sample()[1]
    cached=inputs.value._localization_correction_cache
    original=inputs.tf.lookup_transform.side_effect
    def no_old_tf(target,source,time):
        from tf2_ros import LookupException
        if time.nanoseconds==4_900_000_000:
            raise LookupException("old TF evicted from history")
        return original(target,source,time)
    inputs.tf.lookup_transform.side_effect=no_old_tf
    assert inputs.value._sample()[1]
    assert inputs.value._localization_correction_cache==cached
    inputs.value._odom[-1][0].pose.pose.position.x=.07
    assert inputs.value._sample()==(None,False)
    assert inputs.value._localization_reason=="localization_correction_travel_exceeded"


def test_new_amcl_pose_before_its_tf_uses_prior_valid_correction(inputs):
    assert inputs.value._sample()[1]
    from copy import deepcopy
    new_pose=deepcopy(inputs.pose)
    stamp(new_pose,5.02)
    inputs.value._on_localization_pose(new_pose,{"publisher_gid":inputs.pose_gid})
    # Transform from source scan 5.00 is still the newest observed map->odom.
    assert inputs.value._sample()[1]
    assert inputs.value._localization_correction_cache[1].scan_sim_s==pytest.approx(4.9)


def test_missing_supervisor_pose_time_tf_is_reported_and_stays_fail_closed(inputs,monkeypatch):
    from tf2_ros import LookupException
    events=[]
    original=inputs.tf.lookup_transform.side_effect
    def delayed_transform(target,source,time):
        if target=="odom" and source=="base_link" and time.nanoseconds==4_900_000_000:
            raise LookupException("requested localization time is outside buffered TF history")
        return original(target,source,time)
    inputs.tf.lookup_transform.side_effect=delayed_transform
    monkeypatch.setattr(module,"trace_event",lambda event,**fields:events.append((event,fields)))

    value,has_tf=inputs.value._sample()

    assert value is None and not has_tf
    assert inputs.value._localization_reason=="localization_missing"
    missing=next(fields for event,fields in events
                 if event=="localization_prearm_diagnostic"
                 and fields["detail"]=="odometry_tf_lookup_failed")
    assert "LookupException" in missing["lookup_errors"][0]
    assert "4.9" in str(missing["eligible_pose_stamps_s"])


def test_localization_loss_disarms_the_real_safety_state_machine(inputs):
    from dataclasses import replace
    from robot_aplus_rl.command_supervisor import CommandSafetySupervisor,PolicyCommand,StopReason
    from robot_aplus_rl.offline_control import Velocity
    from robot_aplus_rl.config import load_env_config
    from test_command_supervisor import make_feedback
    value,has_tf=inputs.value._sample()
    feedback=replace(make_feedback(10.11,5.05),inputs=value,has_tf=has_tf,clock_epoch=3,
                     is_localization_required=True,has_valid_localization=has_tf)
    safety=CommandSafetySupervisor(load_env_config())
    assert safety.arm(10.11,feedback)
    assert safety.has_arm_authorization
    inputs.now[0]=10.31
    value,has_tf=inputs.value._sample()
    lost=replace(feedback,inputs=value,has_tf=has_tf,has_valid_localization=False,
                 sim_time=5.1,clock_advanced_at=10.31)
    decision=safety.tick(10.31,PolicyCommand(Velocity(.02,0.),10.31),lost,has_exclusive_route=True)
    assert decision.reason==StopReason.LOCALIZATION_FAULT
    assert not safety.has_arm_authorization
    assert decision.velocity==Velocity()
    # A recovered estimator does not automatically restore control authorization.
    inputs.now[0]=10.32
    estimate=inputs.value._localization_transforms[-1]
    inputs.value._localization_transforms[-1]=replace(estimate,received_wall_s=10.32,scan_sim_s=5.1)
    inputs.value._sim_time=5.1
    scan=inputs.value._scan[0];stamp(scan,5.1);inputs.value._on_scan(scan)
    odom=inputs.value._odom[-1][0];stamp(odom,5.1);inputs.value._on_odom(odom)
    value,has_tf=inputs.value._sample()
    assert has_tf and inputs.value._localization_reason=="valid"
    recovered=replace(feedback,inputs=value,has_tf=has_tf,has_valid_localization=True,
                      sim_time=5.1,clock_advanced_at=10.32)
    assert safety.tick(10.32,PolicyCommand(Velocity(.02,0.),10.32),recovered,
                       has_exclusive_route=True).reason==StopReason.DISARMED


def test_snapshot_exports_localization_dependency_to_both_independent_consumers(inputs):
    inputs.node.count_publishers.return_value=1
    inputs.value._clock_advanced_at=10.1
    feedback=inputs.value.snapshot()
    assert feedback.is_localization_required and feedback.has_valid_localization
    assert feedback.localization_reason=="valid"
    inputs.now[0]=10.31
    feedback=inputs.value.snapshot()
    assert feedback.is_localization_required and not feedback.has_valid_localization
    assert feedback.localization_reason=="localization_stream_stale"


def test_subscription_readiness_never_uses_constructor_ready_or_graph_count_alone(inputs):
    assert not inputs.value.localization_subscription_readiness()["has_matched_subscriptions"]
    inputs.value._localization_subscription_status=dict(monotonic_ns=10_100_000_000,
        pose_matched_publishers=1,tf_matched_publishers=3)
    assert inputs.value.localization_subscription_readiness()["has_matched_subscriptions"]
    inputs.now[0]=10.401
    assert not inputs.value.localization_subscription_readiness()["has_matched_subscriptions"]


def test_subscription_readiness_rejects_unknown_node_metadata(inputs):
    from copy import copy
    unknown=copy(inputs.node.get_publishers_info_by_topic("/amcl_pose")[0])
    unknown.node_name="_NODE_NAME_UNKNOWN_"
    inputs.node.get_publishers_info_by_topic.side_effect=lambda _:[unknown]
    inputs.value._localization_subscription_status=dict(monotonic_ns=10_100_000_000,
        pose_matched_publishers=1,tf_matched_publishers=3)
    assert not inputs.value.localization_subscription_readiness()["has_matched_subscriptions"]
