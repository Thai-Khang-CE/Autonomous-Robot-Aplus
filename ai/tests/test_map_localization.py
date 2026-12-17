from dataclasses import replace
import math
import numpy as np
import pytest
from robot_aplus_rl.map_localization import (
 LocalizationCorrection,MapOdomEstimate,goal_in_odometry_frame,
 localization_covariance_is_valid,localization_rejection_reason,
 localization_correction_is_discontinuous,
)


def covariance():
    a=np.zeros((6,6));a[0,0]=a[1,1]=a[5,5]=.01
    return tuple(a.ravel())


def estimate():return MapOdomEstimate(1.,2.,math.pi/2,5.,10.,3,"gid")
def correction():return LocalizationCorrection(4.9,9.9,3,.01,.02,.04,covariance())
def fields():return dict(now_wall_s=10.1,current_sim_s=5.05,epoch=3,epoch_started_wall_s=9.,
 expected_publisher_gid="gid",odom_x_m=.02,odom_y_m=.02,odom_yaw_rad=.05,
 odom_sim_s=5.02,scan_sim_s=5.)


def test_map_goal_transformation_agrees_with_world_pose_geometry():
    goal=(3.,4.);e=estimate();x,y=goal_in_odometry_frame(*goal,e)
    assert (x,y)==pytest.approx((2.,-2.))
    # Rotation+translation round trip preserves the actual fixed map goal.
    assert (e.x_m+math.cos(e.yaw_rad)*x-math.sin(e.yaw_rad)*y,
            e.y_m+math.sin(e.yaw_rad)*x+math.cos(e.yaw_rad)*y)==pytest.approx(goal)


@pytest.mark.parametrize("yaw",[-math.pi,-1.,0.,1.,math.pi])
def test_frame_invariance_of_goal_distance_and_bearing(yaw):
    e=replace(estimate(),yaw_rad=yaw)
    goal=goal_in_odometry_frame(4.,-2.,e)
    robot_odom=(.3,-.4,.2)
    robot_map=(e.x_m+math.cos(yaw)*.3-math.sin(yaw)*(-.4),
               e.y_m+math.sin(yaw)*.3+math.cos(yaw)*(-.4),yaw+.2)
    bearing_odom=math.atan2(goal[1]-robot_odom[1],goal[0]-robot_odom[0])-robot_odom[2]
    bearing_map=math.atan2(-2.-robot_map[1],4.-robot_map[0])-robot_map[2]
    assert math.sin(bearing_odom)==pytest.approx(math.sin(bearing_map))
    assert math.cos(bearing_odom)==pytest.approx(math.cos(bearing_map))
    assert math.dist(goal,robot_odom[:2])==pytest.approx(math.dist((4.,-2.),robot_map[:2]))


def test_fresh_localization_can_build_the_existing_relative_goal():
    assert localization_rejection_reason(estimate(),correction(),**fields()) is None


@pytest.mark.parametrize("change,reason",[(dict(epoch=4),"localization_previous_epoch"),
 (dict(expected_publisher_gid="rogue"),"localization_publisher_changed"),
 (dict(now_wall_s=10.301),"localization_stream_stale"),
 (dict(current_sim_s=5.301),"localization_measurement_stale_or_future"),
 (dict(current_sim_s=4.99),"localization_measurement_stale_or_future"),
 (dict(odom_sim_s=4.8),"localization_sensor_skew"),
 (dict(odom_x_m=.061),"localization_correction_travel_exceeded"),
 (dict(odom_yaw_rad=.141),"localization_correction_rotation_exceeded"),
 (dict(epoch_started_wall_s=9.95),"localization_correction_outside_epoch")])
def test_invalid_localization_remains_fail_closed(change,reason):
    assert localization_rejection_reason(estimate(),correction(),**(fields()|change))==reason


def test_fresh_tf_receipt_cannot_hide_a_stale_underlying_measurement():
    e=replace(estimate(),scan_sim_s=4.,received_wall_s=10.09)
    assert localization_rejection_reason(e,correction(),**fields())=="localization_measurement_stale_or_future"


def test_stationary_localizer_does_not_need_to_recompute_pose_every_300ms():
    c=replace(correction(),scan_sim_s=1.,received_wall_s=9.1)
    assert localization_rejection_reason(estimate(),c,**fields()) is None


@pytest.mark.parametrize("value",[None,[],[math.nan]*36,[math.inf]*36,[-1.]*36])
def test_invalid_covariance_rejected(value):
    assert not localization_covariance_is_valid(value)


def test_covariance_requires_positive_semidefinite_and_bounded_uncertainty():
    c=np.array(covariance()).reshape(6,6)
    c[0,1]=c[1,0]=.02
    assert not localization_covariance_is_valid(c.ravel())
    c=np.array(covariance()).reshape(6,6);c[0,0]=.1
    assert not localization_covariance_is_valid(c.ravel())
    c=np.array(covariance()).reshape(6,6);c[0,1]=.001
    assert not localization_covariance_is_valid(c.ravel())
    assert localization_covariance_is_valid(covariance())


@pytest.mark.parametrize("change",[dict(x_m=1.251),dict(yaw_rad=math.pi/2+.251),dict(epoch=4),dict(publisher_gid="new")])
def test_discontinuity_requires_explicit_recovery(change):
    assert localization_correction_is_discontinuous(estimate(),replace(estimate(),**change))


def test_normal_small_correction_does_not_create_a_new_epoch_for_every_tf():
    assert not localization_correction_is_discontinuous(estimate(),replace(estimate(),x_m=1.001))


def test_jazzy_mapping_metadata_retains_the_real_endpoint_gid():
    from robot_aplus_rl.map_localization import message_publisher_gid
    gid=bytes(range(24))
    assert message_publisher_gid({"publisher_gid":list(gid),"source_timestamp":123})==gid.hex()


@pytest.mark.parametrize("info",[None,{},dict(publisher_gid=None),dict(publisher_gid=[]),
 dict(publisher_gid=[0]*24),dict(publisher_gid=[1]*23),dict(publisher_gid=[256]*24),
 dict(publisher_gid="abcdef"),dict(publisher_gid=[True]*24)])
def test_invalid_take_metadata_does_not_authorize_localization(info):
    from robot_aplus_rl.map_localization import message_publisher_gid
    assert message_publisher_gid(info) is None
