"""Deterministic episode metric regressions; no ROS initialization or DDS entities."""
import ast
from pathlib import Path
from types import SimpleNamespace
import threading

import pytest

from robot_aplus_rl.navigation_episode import (
    EPISODE_TRAJECTORY_COLUMNS, EpisodeContactHistory, EpisodeFeedbackHistory,
    EpisodeTerminalTiming, EpisodeVelocityHistory, PointGoalEpisodeMonitor,
    episode_current_feedback_failures, observe_episode_feedback,
    require_preparation_contacts_clear, select_episode_feedback_start,
)


def arm():
    return dict(event="armed", state="armed", clock="CLOCK_MONOTONIC", boot_id="boot",
                pid=7, epoch=2, monotonic_ns=100_000_000_000, sim_ns=10_000_000_000)


def raw(sim, *, x=0, y=0, **changes):
    fields = dict(sim=sim, wall=90+sim, boot="boot", pid=7, epoch=2,
                  wheel_targets_zero="true", x=x, y=y, yaw=0)
    fields.update(changes)
    state = fields.pop("state", "leased")
    return state + " " + " ".join(f"{k}={v}" for k, v in fields.items())


def odom(sim, v=0, w=0, *, receipt=None):
    return (90+sim+.0002 if receipt is None else receipt, sim, 0, 0, 0, v, w)


def contact(receipt, unexpected=True):
    return (receipt, "/contact", 0, "robot_aplus::base::collision", "desk::collision", unexpected)


def pipeline(*, start_x=0, goal_x=1):
    monitor = PointGoalEpisodeMonitor(start_sim_s=10, start_x_m=start_x, start_y_m=0,
        goal_x_m=goal_x, goal_y_m=0, coordinate_frame="world")
    feedback = EpisodeFeedbackHistory(arm(), expected_boot_id="boot", expected_epoch=2,
                                     expected_process_id=7)
    velocities = EpisodeVelocityHistory(start_sim_s=10, arm_wall_s=100)
    return SimpleNamespace(monitor=monitor, feedback=feedback, velocities=velocities,
                           contacts=EpisodeContactHistory(100))


def observe(value, sim, *, receipt=None, snapshot=240, **fields):
    return observe_episode_feedback(monitor=value.monitor, feedback=value.feedback,
        velocities=value.velocities, contacts=value.contacts,
        receipt_wall_s=90+sim+.001 if receipt is None else receipt,
        raw=raw(sim, **fields), snapshot_wall_s=snapshot)


def test_A2_future_zero_cannot_replace_causal_motion_inside_goal():
    value = pipeline(start_x=.9)
    value.velocities.extend([odom(10+i*.05, .02 if i < 5 else 0) for i in range(31)], first_row_index=0)
    for i in range(11):
        sample = observe(value, 10+i*.1, x=.9+.02*min(i*.1,.25))
        assert sample.update.outcome is None
        assert sample.velocity.offset_sim_s <= 0
    assert sample.update.stopped_hold_sim_s == pytest.approx(.7)
    assert sample.update.path_length_m == pytest.approx(.005)
    for i in range(11,14):
        sample = observe(value, 10+i*.1, x=.905)
    assert sample.update.outcome == "success"
    assert sample.update.stopped_hold_sim_s == 1
    assert len(sample.csv_row()) == len(EPISODE_TRAJECTORY_COLUMNS)
    row = dict(zip(EPISODE_TRAJECTORY_COLUMNS, sample.csv_row(), strict=True))
    assert row["odom_simulation_time_s"] <= row["simulation_time_s"]
    assert row["odom_coverage_sim_time_s"] >= row["simulation_time_s"]
    assert row["odom_row_index"] == 26


@pytest.mark.parametrize("v,w", [(.02,0), (0,.02)])
def test_all_intervening_moving_odometry_resets_hold(v,w):
    value = pipeline(start_x=.9)
    value.velocities.extend([odom(10+i*.05, v if i==9 else 0, w if i==9 else 0)
                            for i in range(33)], first_row_index=0)
    for i in range(11):
        sample = observe(value, 10+i*.1, x=.9)
        assert sample.update.outcome is None
    assert sample.update.stopped_hold_sim_s == pytest.approx(.5)
    for i in range(11,16):
        sample = observe(value, 10+i*.1, x=.9)
    assert sample.update.outcome == "success"


def test_watermark_wait_is_bounded_and_does_not_advance_metric_cursor():
    value = pipeline()
    value.velocities.extend([odom(10)], first_row_index=0)
    assert observe(value,10.1,snapshot=100.401) is None  # Exactly300 ms from original receipt.
    assert not value.feedback.has_status
    assert value.monitor.previous_sim_s == 10
    with pytest.raises(ValueError,match="coverage missing"):
        observe(value,10.1,snapshot=100.401000001)
    value.velocities.extend([odom(10.1)], first_row_index=1)
    assert observe(value,10.1,snapshot=100.402).update.elapsed_sim_s == .1


@pytest.mark.parametrize("gap_ns,accepted", [(300_000_000,True),(300_000_001,False)])
def test_odometry_coverage_gap_boundary_uses_integer_nanoseconds(gap_ns,accepted):
    value = pipeline()
    end = (10_000_000_000+gap_ns)/1e9
    value.velocities.extend([odom(10),odom(end)],first_row_index=0)
    if accepted:
        assert value.velocities.select(sim_time_s=end,previous_sim_s=10,
            pose_receipt_wall_s=90+end+.001,snapshot_wall_s=101) is not None
    else:
        with pytest.raises(ValueError,match="sample gap"):
            value.velocities.select(sim_time_s=end,previous_sim_s=10,
                pose_receipt_wall_s=90+end+.001,snapshot_wall_s=101)


def test_future_only_odometry_cannot_supply_causal_velocity():
    value = pipeline()
    value.velocities.extend([odom(10.1)], first_row_index=0)
    with pytest.raises(ValueError,match="causal odometry"):
        observe(value,10.1)


@pytest.mark.parametrize("rows", [[odom(10.1),odom(10)], [odom(10),odom(10,v=.02)],
                                  [odom(10,receipt=100.1),odom(10.1,receipt=100.0)]])
def test_rewound_or_conflicting_odometry_is_rejected(rows):
    with pytest.raises(ValueError,match="rewound|conflicting"):
        pipeline().velocities.extend(rows,first_row_index=0)


def test_identical_odometry_duplicate_uses_first_receipt_and_index():
    value=pipeline()
    value.velocities.extend([odom(10),odom(10,receipt=100.01),odom(10.1)], first_row_index=21)
    chosen=value.velocities.select(sim_time_s=10,previous_sim_s=10,
        pose_receipt_wall_s=100.02,snapshot_wall_s=100.2)
    assert chosen.row_index==21 and chosen.receipt_wall_s==100.0002


def test_odometry_receipt_skew_is_not_reinterpreted_as_simulation_age():
    value=pipeline()
    value.velocities.extend([odom(10,receipt=99.6),odom(10.1,receipt=100.1)],first_row_index=0)
    with pytest.raises(ValueError,match="receipt differs"):
        observe(value,10,snapshot=100.2)


def test_B_contacts_are_ordered_by_observed_receipt_with_complete_preterminal_path():
    value=pipeline()
    value.velocities.extend([odom(10+i*.1) for i in range(5)],first_row_index=0)
    value.contacts.extend([contact(100.25)])
    samples=[observe(value,10+i*.1,x=i*.2,receipt=100+i*.1+.01) for i in range(1,4)]
    assert [s.update.outcome for s in samples]==[None,None,"collision"]
    assert samples[-1].update.elapsed_sim_s==.3
    assert samples[-1].update.path_length_m==pytest.approx(.6)


def test_C_terminal_reconciliation_rejects_newly_captured_preterminal_contact():
    value=EpisodeContactHistory(100)
    value.extend([contact(101.005)])
    with pytest.raises(ValueError,match="preterminal contact"):
        value.require_terminal_reconciled(101.01,"success")
    value.require_terminal_reconciled(101.01,"collision")
    value.require_terminal_reconciled(101.0,"success")  # Later observed contact is postterminal.


@pytest.mark.parametrize("receipt",[99.99,99.999999999])
def test_D_preparation_contact_never_falls_outside_both_phases(receipt):
    with pytest.raises(ValueError,match="preparation"):
        select_episode_feedback_start([(100.007,raw(10.006))],[contact(receipt)],arm(),
            expected_boot_id="boot",expected_epoch=2,expected_process_id=7)
    with pytest.raises(ValueError,match="preparation"):
        EpisodeContactHistory(100).extend([contact(receipt)])


def test_arm_boundary_contact_belongs_to_episode_and_ground_contacts_do_not_latch():
    require_preparation_contacts_clear([contact(99.99,False)])
    value=EpisodeContactHistory(100)
    value.extend([contact(99.99,False),contact(100)])
    assert value.collision_at(100)


@pytest.mark.parametrize("sim,receipt,changes,match",[
    (10.2,100.201,{"boot":"other"},"identity"),
    (10.2,100.201,{"pid":99},"identity"),
    (10.2,100.201,{"epoch":8},"identity"),
    (10.2,101.101,{},"stale"),
    (10.2,100.201,{"wall":100.211},"future"),
    (10.2,100.201,{"wall":100.05},"rewound"),
    (10.5,100.501,{},"sample gap"),
    (10.05,100.201,{"wall":100.2},"sample gap"),
    (10.2,100.05,{},"future|rewound"),
    (10.2,100.201,{"state":"expired"},"state"),
])
def test_E_active_feedback_uses_same_stateful_provenance_bounds(sim,receipt,changes,match):
    value=pipeline()
    value.velocities.extend([odom(10+i*.05) for i in range(14)],first_row_index=0)
    assert observe(value,10.1,x=.1).update.outcome is None
    with pytest.raises(ValueError,match=match):
        observe(value,sim,receipt=receipt,x=.2,**changes)
    assert value.monitor.previous_sim_s==10.1


@pytest.mark.parametrize("age_ns,accepted", [(-2_001,False),(-2_000,True),(300_000_000,True),(300_000_001,False)])
def test_original_receipt_age_boundaries_apply_after_initialization(age_ns,accepted):
    value=pipeline()
    value.feedback.accept(100.101,raw(10.1))
    receipt=(100_200_000_000+age_ns)/1e9
    if accepted:
        assert value.feedback.accept(receipt,raw(10.2)) is not None
    else:
        with pytest.raises(ValueError,match="stale or future"):
            value.feedback.accept(receipt,raw(10.2))


def test_F_equal_stamp_conflict_rejected_and_identical_pose_deduplicated():
    value=pipeline()
    value.velocities.extend([odom(10),odom(10.1),odom(10.2)],first_row_index=0)
    first=observe(value,10.1,x=.1)
    same=observe(value,10.1,x=.1,receipt=100.102,wall=100.102)
    assert same.update==first.update
    with pytest.raises(ValueError,match="equal simulation stamp"):
        observe(value,10.1,x=.3,receipt=100.103,wall=100.103)
    assert value.monitor.path_length_m==.1


@pytest.mark.parametrize("has_collision,expected",[(False,"timeout"),(True,"collision")])
def test_G_valid_native_timeout_does_not_override_collision_precedence(has_collision,expected):
    value=pipeline(goal_x=100)
    value.velocities.extend([odom(10+i*.2) for i in range(601)],first_row_index=0)
    if has_collision:
        value.contacts.extend([contact(220.0005)])
    for i in range(1,601):
        sample=observe(value,10+i*.2,state="episode_timeout" if i==600 else "leased")
    assert sample.update.outcome==expected
    assert sample.status.state=="episode_timeout"
    assert sample.update.elapsed_sim_s==120
    assert dict(zip(EPISODE_TRAJECTORY_COLUMNS,sample.csv_row(),strict=True))["outcome"]==expected
    value.contacts.require_terminal_reconciled(sample.receipt_wall_s,expected)


@pytest.mark.parametrize("changes",[{"sim":129.999999999},{"wheel_targets_zero":"false"},{"pid":8}])
def test_invalid_native_timeout_remains_rejected(changes):
    history=EpisodeFeedbackHistory(arm(),expected_boot_id="boot",expected_epoch=2,expected_process_id=7)
    for i in range(1,600):
        history.accept(100+i*.2+.001,raw(10+i*.2))
    values=dict(sim=130,state="episode_timeout")
    values.update(changes)
    sim=values.pop("sim")
    with pytest.raises(ValueError,match="timeout|identity"):
        history.accept(220.001,raw(sim,**values))


def test_H_postterminal_update_is_latched_and_rewind_policy_is_preserved():
    value=pipeline().monitor
    first=value.observe(sim_time_s=10.1,x_m=.2,y_m=0,linear_mps=0,angular_radps=0,frame_id="world",collision=True)
    later=value.observe(sim_time_s=11,x_m=.8,y_m=0,linear_mps=.02,angular_radps=0,frame_id="world")
    assert later is first and later.elapsed_sim_s==.1
    with pytest.raises(ValueError,match="rewound"):
        value.observe(sim_time_s=10,x_m=0,y_m=0,linear_mps=0,angular_radps=0,frame_id="world")


def test_R7_terminal_wall_duration_is_independent_of_stop_and_report_clock():
    timing=EpisodeTerminalTiming(100,101.01,101.02,101.009)
    later_report_clock=107.2
    assert timing.wall_elapsed_s==1.01
    assert later_report_clock-timing.arm_wall_s>timing.wall_elapsed_s+6
    assert timing.observation_wall_s-timing.source_wall_s==pytest.approx(.001)


def test_pilot_terminal_observation_keeps_predeadline_receipt_and_source():
    history = pipeline().feedback
    history.accept(100.102, raw(10.1))
    timing = history.pilot_terminal_timing(
        deadline_ns=100_150_000_000, accepted_wall_s=100.2)
    assert timing.observation_wall_s == 100.102
    assert timing.source_wall_s == 100.1
    assert timing.wall_elapsed_s == .102


@pytest.mark.parametrize(
    "receipt,source,deadline_ns,message",
    [
        (100.151, 100.149, 100_150_000_000, "pre-deadline pose"),
        (100.150, 100.149, 100_150_000_000, "pre-deadline pose"),
        (100.102, 100.1, 100_400_000_001, "stale or future"),
    ],
)
def test_pilot_terminal_rejects_postdeadline_or_stale_pose(receipt, source, deadline_ns, message):
    history = pipeline().feedback
    history.accept(receipt, raw(10.1, wall=source))
    with pytest.raises(ValueError, match=message):
        history.pilot_terminal_timing(deadline_ns=deadline_ns, accepted_wall_s=100.5)


@pytest.mark.parametrize("is_zero_only,expected",[(False,[]),(True,["wheel_target_nonzero"])])
def test_I_mode_aware_live_predicate_preserves_zero_only_requirement(is_zero_only,expected):
    assert episode_current_feedback_failures(["wheel_target_nonzero"],is_zero_only=is_zero_only)==expected
    assert episode_current_feedback_failures(["watchdog_source_stale","wheel_target_nonzero"],
        is_zero_only=is_zero_only)[0]=="watchdog_source_stale"


@pytest.fixture
def observer():
    # Real methods on an uninitialized Python object: no Node construction or rclpy.init.
    import verify_navigation_safety as runner
    value=object.__new__(runner.ReadinessObserver)
    value.contact_lock=threading.Lock()
    value.contact_rows=[]
    value.contact_message_counts={}
    value.first_unexpected_contact_receipt_wall_s=None
    value.watchdog_rows=[]
    value.odom_rows=[]
    return runner,value


def test_C_shared_snapshot_includes_contact_appended_during_watchdog_capture(observer,monkeypatch):
    runner,value=observer
    class AppendDuringSlice(list):
        def __getitem__(self,key):
            result=super().__getitem__(key)
            if isinstance(key,slice):
                value.contact_rows.append(contact(101.005))
            return result
    value.watchdog_rows=AppendDuringSlice([(101.01,raw(11,x=.9))])
    def clock():
        assert value.contact_lock.locked()
        return 101.02
    monkeypatch.setattr(runner.time,"monotonic",clock)
    now,watchdog,odometry,contacts=value.episode_history_snapshot()
    history=EpisodeContactHistory(100)
    history.extend(contacts)
    assert now==101.02 and len(watchdog)==1 and odometry==()
    with pytest.raises(ValueError,match="preterminal"):
        history.require_terminal_reconciled(101.01,"success")


def test_D_callback_latch_and_final_native_arm_gate(observer,monkeypatch):
    runner,value=observer
    def clock():
        assert value.contact_lock.locked()
        return 99.99
    monkeypatch.setattr(runner.time,"monotonic",clock)
    value.require_preparation_contacts_clear()
    pair=SimpleNamespace(collision1=SimpleNamespace(name="robot_aplus::base::collision"),
                         collision2=SimpleNamespace(name="desk::collision"))
    value._on_contact("/contact",SimpleNamespace(contact=[pair]))
    assert value.first_unexpected_contact_receipt_wall_s==99.99
    with pytest.raises(RuntimeError,match="preparation"):
        value.require_preparation_contacts_clear(arm_wall_s=100)
    source=ast.parse(Path(runner.__file__).read_text())
    run=next(n for n in source.body if isinstance(n,ast.FunctionDef) and n.name=="run")
    assignment=next(n for n in ast.walk(run) if isinstance(n,ast.Assign) and
        any(isinstance(t,ast.Name) and t.id=="arm_trigger_started_ns" for t in n.targets))
    parent=next(n for n in ast.walk(run) if hasattr(n,"body") and isinstance(n.body,list) and assignment in n.body)
    i=parent.body.index(assignment)
    preparation_guard=next(n for n in parent.body[:i] if isinstance(n,ast.Expr)
        and isinstance(n.value,ast.Call) and isinstance(n.value.func,ast.Attribute)
        and n.value.func.attr=="require_preparation_contacts_clear")
    guard_index=parent.body.index(preparation_guard)
    assert guard_index < i
    gate=compile(ast.Module(body=parent.body[guard_index:i+2],type_ignores=[]),runner.__file__,"exec")
    sent=[]
    with pytest.raises(RuntimeError,match="preparation"):
        exec(gate,dict(observer=value,time=runner.time,handoff=lambda *args:sent.append(args),
                       publish_arm_token=lambda _:None,arm_client_trigger_path=Path("unused"),
                       policy_mode=False))
    assert sent==[]


def test_nav2_plugin_metadata_matches_the_selected_configuration(observer):
    runner, _ = observer
    controller = "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    planner = "nav2_navfn_planner::NavfnPlanner"
    config = {
        "controller_server": {"ros__parameters": {
            "controller_plugins": ["FollowPath"], "FollowPath": {"plugin": controller},
        }},
        "planner_server": {"ros__parameters": {
            "planner_plugins": ["GridBased"], "GridBased": {"plugin": planner},
        }},
    }
    assert runner.configured_nav2_plugins(config) == {
        "configured_controller_plugins": {"FollowPath": controller},
        "configured_planner_plugins": {"GridBased": planner},
    }


def test_closer_nav2_validation_goal_preserves_the_existing_safety_guard(observer):
    runner, _ = observer
    assert runner.nav2_safety_goal_tolerance(.20, is_nav2_validation=True) == .24
    assert runner.nav2_safety_goal_tolerance(.25, is_nav2_validation=True) == .25
    assert runner.nav2_safety_goal_tolerance(.24, is_nav2_validation=False) == .24
    with pytest.raises(ValueError, match="validated profile interval"):
        runner.nav2_safety_goal_tolerance(.20, is_nav2_validation=False)
    with pytest.raises(ValueError, match="validated profile interval"):
        runner.nav2_safety_goal_tolerance(.19, is_nav2_validation=True)


def test_I_actual_initialization_uses_shared_mode_aware_predicate(observer):
    runner,value=observer
    value.freshness_failures=lambda **kwargs:["wheel_target_nonzero"]
    tree=ast.parse(Path(runner.__file__).read_text())
    assignment=next(n for n in ast.walk(tree) if isinstance(n,ast.Assign) and
        any(isinstance(t,ast.Name) and t.id=="initial_feedback_failures" for t in n.targets))
    parent=next(n for n in ast.walk(tree) if hasattr(n,"body") and isinstance(n.body,list) and assignment in n.body)
    i=parent.body.index(assignment)
    code=compile(ast.Module(body=parent.body[i:i+2],type_ignores=[]),runner.__file__,"exec")
    base=dict(observer=value,episode_current_feedback_failures=episode_current_feedback_failures)
    exec(code,dict(base,terminal_drain_zero_only=False))
    with pytest.raises(RuntimeError,match="wheel_target_nonzero"):
        exec(code,dict(base,terminal_drain_zero_only=True))
@pytest.mark.parametrize("is_zero_only",[False,True])
def test_historical_nonzero_wheel_targets_allowed_only_for_moving_episode(is_zero_only):
    history=EpisodeFeedbackHistory(arm(),expected_boot_id="boot",expected_epoch=2,
                                  expected_process_id=7,is_zero_only=is_zero_only)
    if is_zero_only:
        with pytest.raises(ValueError,match="historical wheel target"):
            history.accept(100.101,raw(10.1,wheel_targets_zero="false"))
    else:
        assert history.accept(100.101,raw(10.1,wheel_targets_zero="false")) is not None


def test_preterminal_odometry_arriving_during_stop_cannot_rewrite_closed_prefix():
    value=pipeline(start_x=.9)
    value.velocities.extend([odom(10+i*.1) for i in range(12)],first_row_index=0)
    for i in range(11):
        sample=observe(value,10+i*.1,x=.9)
    assert sample.update.outcome=="success"
    with pytest.raises(ValueError,match="rewound"):
        value.velocities.extend([odom(10.5,v=.02,receipt=101.2)],first_row_index=12,snapshot_wall_s=101.3)


def test_odometry_receipt_cannot_be_later_than_shared_snapshot():
    with pytest.raises(ValueError,match="after its metric snapshot"):
        pipeline().velocities.extend([odom(10,receipt=100.1)],first_row_index=0,snapshot_wall_s=100.099)


def test_feedback_is_rejected_before_waiting_for_odometry():
    value=pipeline()
    with pytest.raises(ValueError,match="identity"):
        observe(value,10.1,boot="other",snapshot=100.11)
    assert not value.feedback.has_status


def test_R7_actual_result_fields_keep_terminal_time_separate_from_report_time(observer):
    runner,_=observer
    tree=ast.parse(Path(runner.__file__).read_text())
    episode=next(n for n in ast.walk(tree) if isinstance(n,ast.Dict) and
        any(isinstance(k,ast.Constant) and k.value=="native_arm_to_timeout_wall_s" for k in n.keys))
    selected={"wall_elapsed_s","run_wall_elapsed_s_including_stop_and_reporting","native_arm_to_timeout_wall_s"}
    entries=[(k,v) for k,v in zip(episode.keys,episode.values,strict=True)
             if isinstance(k,ast.Constant) and k.value in selected]
    expression=ast.Expression(body=ast.Dict(keys=[k for k,v in entries],values=[v for k,v in entries]))
    values=eval(compile(ast.fix_missing_locations(expression),runner.__file__,"eval"),dict(
        episode_terminal_timing=EpisodeTerminalTiming(100,101.01,101.02,101.009),
        episode_wall_start=100,time=SimpleNamespace(monotonic=lambda:107.2),
        terminal_timeout_event={"monotonic_ns":101_009_000_000},
        episode_arm_event={"monotonic_ns":100_000_000_000}))
    assert values["wall_elapsed_s"]==1.01
    assert values["native_arm_to_timeout_wall_s"]==1.009
    assert values["run_wall_elapsed_s_including_stop_and_reporting"]==pytest.approx(7.2)


@pytest.mark.parametrize("callback",["_on_watchdog","_on_odom"])
def test_metric_callback_timestamps_and_appends_under_shared_lock(observer,monkeypatch,callback):
    runner,value=observer
    def clock():
        assert value.contact_lock.locked()
        return 100.11
    monkeypatch.setattr(runner.time,"monotonic",clock)
    if callback=="_on_watchdog":
        value.watchdog_epoch=None
        value._on_watchdog(SimpleNamespace(data=raw(10.1)))
        assert value.watchdog_rows[0][0]==100.11
    else:
        value.odom_count=0
        message=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=10,nanosec=100_000_000)),
            pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0.,y=0.),
                orientation=SimpleNamespace(w=1.,x=0.,y=0.,z=0.))),
            twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=0.),angular=SimpleNamespace(z=0.))))
        value._on_odom(message)
        assert value.odom_rows[0][0]==100.11


@pytest.mark.parametrize("changes",[{"observation_wall_s":99.9},{"accepted_wall_s":101.0},
                                     {"source_wall_s":100.0},{"source_wall_s":102.0}])
def test_terminal_timing_rejects_mixed_or_regressive_monotonic_times(changes):
    fields=dict(arm_wall_s=100,observation_wall_s=101.01,accepted_wall_s=101.02,source_wall_s=101.009)
    fields.update(changes)
    with pytest.raises(ValueError,match="monotonic provenance"):
        EpisodeTerminalTiming(**fields)

def test_equidistant_source_samples_always_choose_past_velocity():
    value=pipeline()
    value.velocities.extend([odom(10,v=.02),odom(10.2)],first_row_index=0)
    selected=value.velocities.select(sim_time_s=10.1,previous_sim_s=10,
        pose_receipt_wall_s=100.101,snapshot_wall_s=100.3)
    assert selected.simulation_time_s==10
    assert selected.linear_mps==.02 and not selected.interval_is_stopped
    assert selected.offset_sim_s==-.1 and selected.coverage_sim_s==10.2


def test_postterminal_contact_does_not_fabricate_an_earlier_collision_time():
    value=EpisodeContactHistory(100)
    value.extend([contact(101.02)])
    value.require_terminal_reconciled(101.01,"success")
    assert not value.collision_at(101.01)
    assert value.collision_at(101.02)
