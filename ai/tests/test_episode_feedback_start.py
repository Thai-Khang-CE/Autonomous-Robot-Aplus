"""Episode setup must retain observed post-arm history rather than inventing a sample gap."""
import pytest

from robot_aplus_rl.navigation_episode import (
    PointGoalEpisodeMonitor, EpisodeContactHistory, consume_episode_rows, select_episode_feedback_start,
)


def arm():
    return dict(event="armed",state="armed",clock="CLOCK_MONOTONIC",
                boot_id="boot",pid=7,epoch=2,monotonic_ns=100_000_000_000,
                sim_ns=10_000_000_000)


def raw_status(sim=10.006,wall=100.006,**changes):
    fields=dict(sim=sim,wall=wall,boot="boot",pid=7,epoch=2,wheel_targets_zero="true")
    fields.update(changes)
    state=fields.pop("state","leased")
    return state+" "+" ".join(f"{key}={value}" for key,value in fields.items())


def select(rows,contacts=()):
    return select_episode_feedback_start(
        rows,contacts,arm(),expected_boot_id="boot",expected_epoch=2,expected_process_id=7)


def test_delayed_setup_uses_actual_first_status_and_retains_continuous_history():
    rows=[(99.99,raw_status(9.99,99.98,state="zero_only"))]
    rows.extend((100+delta+.001,raw_status(10+delta,100+delta))
                for delta in [.006,.026,.046,.146,.246,.312])
    start=select(rows)
    assert start.watchdog_row_index==1
    assert start.first_status.simulation_time_s==pytest.approx(10.006)
    assert rows[-1][0]-start.arm_wall_s>.300
    next_cursor,batch=consume_episode_rows(rows,start.watchdog_row_index)
    assert len(batch)==6 and next_cursor==len(rows)


def test_pre_arm_payload_arriving_after_arm_cannot_become_initial_feedback():
    rows=[(100.001,raw_status(9.99,99.999,state="zero_only")),
          (100.008,raw_status())]
    assert select(rows).watchdog_row_index==1


@pytest.mark.parametrize("delta",[.300000001,.312])
def test_true_missing_initial_sample_beyond_original_limit_is_rejected(delta):
    with pytest.raises(ValueError,match="sample gap"):
        select([(100+delta+.001,raw_status(10+delta,100+delta))])


def test_original300ms_initial_limit_is_inclusive():
    assert select([(100.301,raw_status(10.3,100.3))]).watchdog_row_index==0


def test_missing_middle_history_cannot_be_replaced_with_fresh_latest_status():
    with pytest.raises(ValueError,match="sample gap"):
        select([(100.007,raw_status()),(100.408,raw_status(10.407,100.407))])


@pytest.mark.parametrize("changes",[
    {"boot":"old"},{"pid":8},{"epoch":3},
])
def test_post_arm_history_from_other_process_boot_or_epoch_is_rejected(changes):
    with pytest.raises(ValueError,match="identity"):
        select([(100.007,raw_status(**changes))])


@pytest.mark.parametrize("state",["expired","emergency_stop","reset","zero_only"])
def test_wrong_post_arm_state_cannot_supply_a_start(state):
    with pytest.raises(ValueError,match="state"):
        select([(100.007,raw_status(state=state))])


def test_stale_at_original_receipt_is_rejected_even_for_metrics():
    with pytest.raises(ValueError,match="stale"):
        select([(100.307,raw_status())])


def test_future_source_timestamp_is_rejected():
    with pytest.raises(ValueError,match="future"):
        select([(100.005997,raw_status())])


def test_simulation_rewind_in_retained_initial_history_is_rejected():
    with pytest.raises(ValueError,match="sample gap"):
        select([(100.101,raw_status(10.1,100.1)),
                (100.102,raw_status(10.05,100.101))])


@pytest.mark.parametrize("rows",[
    [],[(99.99,raw_status(9.98,99.98))],
    [(100.01,"not a status")],[(float("nan"),raw_status())],
    [(True,raw_status())],
])
def test_missing_or_malformed_start_is_rejected(rows):
    with pytest.raises(ValueError):
        select(rows)


def test_contact_observed_after_arm_during_preparation_is_retained():
    contacts=[(99.9,"ground",0,"wheel","ground",False),
              (100.02,"obstacle",0,"base","desk",True)]
    start=select([(100.007,raw_status())],contacts)
    cursor,batch=consume_episode_rows(contacts,start.contact_row_index)
    assert start.contact_row_index==1 and cursor==2
    monitor=PointGoalEpisodeMonitor(start_sim_s=10,start_x_m=0,start_y_m=0,
                                    goal_x_m=2,goal_y_m=0,coordinate_frame="world")
    history=EpisodeContactHistory(start.arm_wall_s)
    history.extend(batch)
    update=monitor.observe(sim_time_s=10.006,x_m=0,y_m=0,linear_mps=0,angular_radps=0,
                           frame_id="world",collision=history.collision_at(100.007))
    assert update.outcome is None
    update=monitor.observe(sim_time_s=10.026,x_m=0,y_m=0,linear_mps=0,angular_radps=0,
                           frame_id="world",collision=history.collision_at(100.027))
    assert update.outcome=="collision"


def test_captured_batch_cursor_does_not_skip_a_concurrent_append():
    class AppendingList(list):
        has_appended=False
        def __getitem__(self,key):
            value=super().__getitem__(key)
            if isinstance(key,slice) and not self.has_appended:
                self.has_appended=True
                self.append("late")
            return value
    rows=AppendingList(["first","second"])
    cursor,batch=consume_episode_rows(rows,0)
    assert cursor==2 and batch==("first","second")
    cursor,batch=consume_episode_rows(rows,cursor)
    assert cursor==3 and batch==("late",)


@pytest.mark.parametrize("cursor",[-1,True,2,.5])
def test_invalid_cursor_is_rejected(cursor):
    with pytest.raises(ValueError):
        consume_episode_rows(["first"],cursor)
