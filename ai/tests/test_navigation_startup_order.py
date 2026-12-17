"""Exercise explicit lifecycle activation without creating actuator publishers."""

from pathlib import Path
import json
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("gz.transport13")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import verify_navigation_safety as verifier


def test_unknown_renderer_rejects_before_reading_manifest_or_starting_processes(tmp_path):
    output = tmp_path / 'never_created'
    with pytest.raises(ValueError, match='unsupported rendering backend'):
        verifier.run(tmp_path / 'absent.yaml', 'unused', output, rendering_backend='unknown')
    assert not output.exists()


def test_candidate_renderer_cannot_run_a_frozen_held_out_entry(tmp_path):
    output = tmp_path / 'never_created'
    with pytest.raises(ValueError, match='separately qualified frozen benchmark contract'):
        verifier.run(tmp_path / 'absent.yaml', 'unused', output, rendering_backend='wsl_d3d12',
                     benchmark_plan_path=tmp_path / 'absent_plan.json')
    assert not output.exists()


@pytest.mark.parametrize('options', [
    {'algorithm': 'ppo'}, {'algorithm': 'sac'}, {'pulse_duration_s': .8},
    {'pulse_linear_mps': .01}, {'pulse_angular_radps': .01},
    {'policy_pilot_window_s': 1.0}, {'navigation_pilot_window_s': 10.0},
    {'qualify_motion_envelope': True}, {'prearm_only': False},
])
def test_unqualified_renderer_cannot_authorize_policy_or_motion(tmp_path, options):
    output = tmp_path / 'never_created'
    parameters = {'prearm_only': True, **options}
    with pytest.raises(ValueError, match='restricted to explicit zero-only verification'):
        verifier.run(tmp_path / 'absent.yaml', 'unused', output,
                     rendering_backend='wsl_d3d12', **parameters)
    assert not output.exists()


@pytest.fixture
def startup(monkeypatch, tmp_path):
    now = [10.0]
    future = Mock()
    future.done.return_value = True
    future.result.return_value = SimpleNamespace(success=True)
    client = Mock()
    client.service_is_ready.return_value = True
    client.call_async.return_value = future
    observer = SimpleNamespace(
        clock_rewinds=0, watchdog_epoch=4, clock_sim=12.0, boot_id="fixture-boot",
        nav2_supervisor_armed=False, nav2_downstream_armed=False,
        nav2_goal_authorized=False, nav2_goal_published=False,
        navigation_startup_client=client,
        synchronized_map_odom_sample=Mock(return_value=object()),
        freshness_failures=Mock(return_value=[]),
    )
    launch = Mock()
    launch.poll.return_value = None
    monkeypatch.setattr(verifier.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(verifier, "_wait_for_executor", lambda _: now.__setitem__(0, now[0] + .1))
    observed = {}

    def wait_states(*args, **kwargs):
        observed.update(kwargs)
        kwargs["readiness_guard"]()
        return {name: "active" for name in args[3]}

    monkeypatch.setattr(verifier, "_wait_for_lifecycle_nodes", wait_states)
    return SimpleNamespace(
        observer=observer, client=client, future=future, launch=launch, now=now,
        observed=observed, path=tmp_path / "startup.jsonl",
        run=lambda: verifier._start_navigation_after_localization(
            observer, object(), launch, ("/controller_server", "/smoother_server"),
            timeout_s=.5, trace_path=tmp_path / "startup.jsonl",
        ),
    )


def test_fresh_localization_starts_once_with_shared_deadline_and_no_arm(startup):
    assert set(startup.run().values()) == {"active"}
    startup.client.call_async.assert_called_once()
    assert startup.client.call_async.call_args.args[0].command == 0
    assert startup.observed["timeout_s"] == pytest.approx(.3)
    assert not startup.observer.nav2_supervisor_armed
    assert not startup.observer.nav2_downstream_armed
    text = startup.path.read_text()
    assert "navigation_startup_request" in text
    assert "navigation_startup_acknowledged" in text


@pytest.fixture
def localization_startup(monkeypatch, tmp_path):
    now = [20.0]
    future = Mock()
    future.done.return_value = True
    future.result.return_value = SimpleNamespace(success=True)
    client = Mock()
    client.service_is_ready.return_value = True
    client.call_async.return_value = future
    status_future = Mock()
    status_future.done.return_value = True
    status_future.result.return_value = SimpleNamespace(success=False, message="inactive")
    status_client = Mock()
    status_client.service_is_ready.return_value = True
    status_client.call_async.return_value = status_future
    observer = SimpleNamespace(
        clock_rewinds=0, watchdog_epoch=5, clock_sim=2.0, boot_id="localization-fixture-boot",
        nav2_supervisor_armed=False, nav2_downstream_armed=False,
        nav2_goal_authorized=False, nav2_goal_published=False,
        localization_status_client=status_client,
        localization_startup_client=client,
        freshness_failures=Mock(return_value=[]),
    )
    launch = Mock()
    launch.poll.return_value = None
    monkeypatch.setattr(verifier.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(verifier, "_wait_for_executor", lambda _: now.__setitem__(0, now[0] + .1))
    observed = []
    state_results = [
        {"/map_server": "unconfigured", "/amcl": "unconfigured"},
        {"/map_server": "active", "/amcl": "active"},
    ]

    def wait_states(*args, **kwargs):
        observed.append(kwargs)
        kwargs["readiness_guard"]()
        return state_results.pop(0)

    monkeypatch.setattr(verifier, "_wait_for_lifecycle_nodes", wait_states)
    return SimpleNamespace(
        observer=observer, client=client, future=future, status_client=status_client,
        status_future=status_future, launch=launch, now=now,
        observed=observed, path=tmp_path / "localization-startup.jsonl",
        run=lambda timeout_s=.5: verifier._start_localization_once(
            observer, object(), launch, ("/map_server", "/amcl"),
            timeout_s=timeout_s, trace_path=tmp_path / "localization-startup.jsonl",
        ),
    )


def test_localization_waits_for_observed_unconfigured_states_then_starts_once(localization_startup):
    assert localization_startup.run() == {"/map_server": "active", "/amcl": "active"}
    localization_startup.status_client.call_async.assert_called_once()
    localization_startup.client.call_async.assert_called_once()
    assert localization_startup.client.call_async.call_args.args[0].command == 0
    assert localization_startup.observed[0]["target_state_id"] == (
        verifier.LifecycleState.PRIMARY_STATE_UNCONFIGURED
    )
    assert localization_startup.observed[0]["target_state_label"] == "unconfigured"
    assert localization_startup.observed[1]["readiness_guard"]
    assert not localization_startup.observer.nav2_supervisor_armed
    assert not localization_startup.observer.nav2_downstream_armed
    text = localization_startup.path.read_text()
    assert "localization_manager_inactive_observed" in text
    assert "localization_startup_request" in text
    assert "localization_startup_acknowledged" in text


def test_localization_autostart_is_disabled_for_qualified_verifier():
    assert verifier.LOCALIZATION_LIFECYCLE_AUTOSTART_ENABLED is False


def test_localization_startup_rejects_non_unconfigured_nodes(monkeypatch, localization_startup):
    monkeypatch_states = {"/map_server": "inactive [2]", "/amcl": "unconfigured"}
    localization_startup.observed.clear()

    def wait_states(*args, **kwargs):
        kwargs["readiness_guard"]()
        return monkeypatch_states

    monkeypatch.setattr(verifier, "_wait_for_lifecycle_nodes", wait_states)
    with pytest.raises(RuntimeError, match="not unconfigured"):
        localization_startup.run()
    localization_startup.client.call_async.assert_not_called()


def test_localization_manager_status_must_be_observed_inactive(localization_startup):
    localization_startup.status_future.result.return_value.success = True
    with pytest.raises(RuntimeError, match="already active"):
        localization_startup.run()
    localization_startup.status_client.call_async.assert_called_once()
    localization_startup.client.call_async.assert_not_called()


def test_localization_manager_status_timeout_sends_no_startup_request(localization_startup):
    localization_startup.status_client.service_is_ready.return_value = False
    with pytest.raises(TimeoutError, match="status service was not ready"):
        localization_startup.run(timeout_s=.3)
    localization_startup.status_client.call_async.assert_not_called()
    localization_startup.client.call_async.assert_not_called()


def test_localization_manager_status_response_timeout_is_not_retried(localization_startup):
    localization_startup.status_future.done.return_value = False
    with pytest.raises(TimeoutError, match="status probe did not respond"):
        localization_startup.run(timeout_s=.3)
    localization_startup.status_client.call_async.assert_called_once()
    localization_startup.status_future.cancel.assert_called_once()
    localization_startup.client.call_async.assert_not_called()
    requested, timed_out = [json.loads(line) for line in localization_startup.path.read_text().splitlines()]
    assert requested["event"] == "localization_manager_status_requested"
    assert timed_out["event"] == "localization_manager_status_response_timeout"
    assert requested["requested_monotonic_ns"] == timed_out["requested_monotonic_ns"]
    assert timed_out["service_ready_at_timeout"] is True
    assert timed_out["elapsed_ns"] >= 0


def test_localization_manager_rejection_is_not_retried(localization_startup):
    localization_startup.future.result.return_value.success = False
    with pytest.raises(RuntimeError, match="rejected startup"):
        localization_startup.run()
    localization_startup.client.call_async.assert_called_once()


def test_localization_manager_timeout_is_not_retried_and_cancels_observer_future(
        localization_startup):
    localization_startup.future.done.return_value = False
    with pytest.raises(TimeoutError, match="did not acknowledge"):
        localization_startup.run(timeout_s=.3)
    localization_startup.client.call_async.assert_called_once()
    localization_startup.future.cancel.assert_called_once()


def test_localization_startup_aborts_if_watchdog_epoch_changes_before_request(
        localization_startup):
    def change_epoch():
        localization_startup.observer.watchdog_epoch += 1
        return False

    localization_startup.client.service_is_ready.side_effect = change_epoch
    with pytest.raises(RuntimeError, match="epoch"):
        localization_startup.run()
    localization_startup.client.call_async.assert_not_called()


@pytest.mark.parametrize("invalid", ["missing_tf", "stale_data", "already_armed", "goal_authorized"])
def test_startup_rejects_invalid_preconditions_before_sending(startup, invalid):
    if invalid == "missing_tf":
        startup.observer.synchronized_map_odom_sample.return_value = None
    elif invalid == "stale_data":
        startup.observer.freshness_failures.return_value = ["scan_stale"]
    elif invalid == "already_armed":
        startup.observer.nav2_supervisor_armed = True
    else:
        startup.observer.nav2_goal_authorized = True
    with pytest.raises(RuntimeError):
        startup.run()
    startup.client.call_async.assert_not_called()


@pytest.mark.parametrize("boundary", ["clock_rewinds", "watchdog_epoch"])
def test_epoch_change_during_service_discovery_prevents_startup(startup, boundary):
    def changed():
        setattr(startup.observer, boundary, getattr(startup.observer, boundary) + 1)
        return False
    startup.client.service_is_ready.side_effect = changed
    with pytest.raises(RuntimeError, match="epoch"):
        startup.run()
    startup.client.call_async.assert_not_called()


def test_lifecycle_rejection_is_not_retried(startup):
    startup.future.result.return_value.success = False
    with pytest.raises(RuntimeError, match="rejected startup"):
        startup.run()
    startup.client.call_async.assert_called_once()


def test_response_timeout_is_not_retried_and_never_waits_for_states(startup):
    startup.future.done.return_value = False
    with pytest.raises(TimeoutError, match="acknowledge"):
        startup.run()
    startup.client.call_async.assert_called_once()
    assert not startup.observed


def test_service_discovery_timeout_sends_no_request(startup):
    startup.client.service_is_ready.return_value = False
    with pytest.raises(TimeoutError, match="service was not ready"):
        startup.run()
    startup.client.call_async.assert_not_called()


def test_freshness_loss_while_waiting_for_response_aborts(startup):
    def stale():
        startup.observer.freshness_failures.return_value = ["map_odom_tf_invalid_or_unsynchronized"]
        return False
    startup.future.done.side_effect = stale
    with pytest.raises(RuntimeError, match="not fresh"):
        startup.run()
    startup.client.call_async.assert_called_once()


def test_localization_only_does_not_create_or_call_navigation_client(tmp_path):
    assert verifier._start_navigation_after_localization(
        object(), object(), object(), (), 1.0, tmp_path / "unused.jsonl"
    ) == {}
    assert not (tmp_path / "unused.jsonl").exists()


def test_lifecycle_state_probe_retries_a_stalled_response_without_authorizing_early(
        monkeypatch, tmp_path):
    class FakeFuture:
        def __init__(self, done, result=None):
            self._done = done
            self._result = result
            self.cancelled = False

        def done(self):
            return self._done

        def result(self):
            return self._result

        def cancel(self):
            self.cancelled = True
            return True

    active = SimpleNamespace(
        current_state=SimpleNamespace(
            id=verifier.LifecycleState.PRIMARY_STATE_ACTIVE, label="active"
        )
    )
    first = FakeFuture(False)
    second = FakeFuture(True, active)
    client = Mock()
    client.service_is_ready.return_value = True
    client.call_async.side_effect = [first, second]
    observer = SimpleNamespace(
        boot_id="fixture-boot", create_client=Mock(return_value=client)
    )
    launch = Mock()
    launch.poll.return_value = None
    now = [10.0]
    monkeypatch.setattr(verifier.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(verifier.time, "monotonic_ns", lambda: int(now[0] * 1_000_000_000))
    monkeypatch.setattr(
        verifier, "_wait_for_executor",
        lambda _: now.__setitem__(0, now[0] + 0.1),
    )
    trace_path = tmp_path / "lifecycle.jsonl"

    states = verifier._wait_for_lifecycle_nodes(
        observer, object(), launch, ("/amcl",), timeout_s=4.0,
        trace_path=trace_path,
    )

    assert states == {"/amcl": "active"}
    assert client.call_async.call_count == 2
    assert first.cancelled
    rows = [json.loads(line) for line in trace_path.read_text().splitlines()]
    assert [row["state"] for row in rows] == [
        "service response timeout; retry scheduled", "active"
    ]
    assert rows[0]["attempt"] == 1
    assert rows[1]["attempt"] == 2


def test_lifecycle_state_probe_requires_an_observed_unconfigured_state(monkeypatch, tmp_path):
    class FakeFuture:
        def done(self):
            return True

        def result(self):
            return SimpleNamespace(current_state=SimpleNamespace(
                id=verifier.LifecycleState.PRIMARY_STATE_UNCONFIGURED,
                label="unconfigured",
            ))

        def cancel(self):
            return True

    client = Mock()
    client.service_is_ready.return_value = True
    client.call_async.return_value = FakeFuture()
    observer = SimpleNamespace(boot_id="unconfigured-fixture-boot",
                               create_client=Mock(return_value=client))
    launch = Mock()
    launch.poll.return_value = None
    now = [12.0]
    monkeypatch.setattr(verifier.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(verifier.time, "monotonic_ns", lambda: int(now[0] * 1_000_000_000))
    monkeypatch.setattr(verifier, "_wait_for_executor", lambda _: None)
    trace_path = tmp_path / "unconfigured-lifecycle.jsonl"

    states = verifier._wait_for_lifecycle_nodes(
        observer, object(), launch, ("/amcl",), timeout_s=1.0,
        trace_path=trace_path,
        target_state_id=verifier.LifecycleState.PRIMARY_STATE_UNCONFIGURED,
        target_state_label="unconfigured",
    )

    assert states == {"/amcl": "unconfigured"}
    row = json.loads(trace_path.read_text().splitlines()[0])
    assert row["state_id"] == verifier.LifecycleState.PRIMARY_STATE_UNCONFIGURED
    assert row["state_label"] == "unconfigured"


def test_get_state_stops_querying_a_node_once_it_reaches_the_requested_state(monkeypatch, tmp_path):
    clock = [10.0]
    monkeypatch.setattr(verifier.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(
        verifier.time, "monotonic_ns", lambda: round(clock[0] * 1_000_000_000)
    )
    monkeypatch.setattr(verifier, "_wait_for_executor", lambda _: clock.__setitem__(0, clock[0] + .1))
    state_id = verifier.LifecycleState.PRIMARY_STATE_UNCONFIGURED
    first, delayed = Mock(), Mock()
    first.service_is_ready.return_value = True
    delayed.service_is_ready.side_effect = lambda: clock[0] >= 11.0
    for client in (first, delayed):
        client.call_async.return_value.done.return_value = True
        client.call_async.return_value.result.return_value = SimpleNamespace(
            current_state=SimpleNamespace(id=state_id, label="unconfigured")
        )
    observer = SimpleNamespace(boot_id="probe", create_client=Mock(side_effect=[first, delayed]))
    launch = Mock()
    launch.poll.return_value = None
    guard = Mock()
    states = verifier._wait_for_lifecycle_nodes(
        observer, object(), launch, ("/amcl", "/map_server"), 2.0,
        tmp_path / "lifecycle.jsonl", readiness_guard=guard,
        target_state_id=state_id, target_state_label="unconfigured",
    )
    assert states == {"/amcl": "unconfigured", "/map_server": "unconfigured"}
    first.call_async.assert_called_once()
    delayed.call_async.assert_called_once()
    assert guard.call_count >= 10


def test_verifier_uses_pinned_held_out_protocol_and_contract(tmp_path, monkeypatch):
    import hashlib

    monkeypatch.setattr(verifier, "REPOSITORY_ROOT", tmp_path)
    monkeypatch.setattr(verifier, "DEFAULT_EXPERIMENT_PROTOCOL_PATH", tmp_path / "absent.yaml")
    protocol = tmp_path / "protocol.yaml"
    contract = tmp_path / "contract.yaml"
    protocol.write_text(
        "protocol_status: user_authorized_working_protocol\n"
        "motion_authorization: {granted_by_user: true, physical_hardware: false}\n"
        "episode: {goal_frame: world}\n"
        "benchmark: {runtime_contract: contract.yaml}\n"
    )
    contract.write_text("identity: frozen-candidate\n")
    paths = {"protocol": str(protocol), "runtime_contract": str(contract)}
    hashes = {key: hashlib.sha256(Path(value).read_bytes()).hexdigest() for key, value in paths.items()}
    plan = {
        "config_paths": paths, "config_sha256": hashes,
        "protocol_status": "user_authorized_working_protocol",
        "motion_authorization": {"granted_by_user": True, "physical_hardware": False},
    }

    _, actual_contract = verifier._load_navigation_protocol(plan)
    assert actual_contract == {"identity": "frozen-candidate"}
    with pytest.raises(ValueError, match="plan motion authorization differs"):
        verifier._load_navigation_protocol({**plan, "motion_authorization": {}})

    contract.write_text("identity: changed\n")
    with pytest.raises(ValueError, match="runtime_contract contents differ"):
        verifier._load_navigation_protocol(plan)

    hashes["runtime_contract"] = hashlib.sha256(contract.read_bytes()).hexdigest()
    protocol.write_text(protocol.read_text().replace("contract.yaml", "other.yaml"))
    hashes["protocol"] = hashlib.sha256(protocol.read_bytes()).hexdigest()
    with pytest.raises(ValueError, match="runtime contract differs from the frozen plan"):
        verifier._load_navigation_protocol(plan)

    protocol.write_text(protocol.read_text().replace("granted_by_user: true", "granted_by_user: false"))
    hashes["protocol"] = hashlib.sha256(protocol.read_bytes()).hexdigest()
    with pytest.raises(ValueError, match="does not record Gazebo-only user authorization"):
        verifier._load_navigation_protocol(plan)


@pytest.mark.parametrize("topics", [("/contact/shared", "/contact/shared"), ("/contact/valid", "")])
def test_contact_roster_rejects_duplicate_or_missing_sensor_topics(tmp_path, topics):
    world = tmp_path / "world.sdf"
    sensors = "".join(
        f'<sensor type="contact"><contact><topic>{topic}</topic></contact></sensor>'
        for topic in topics
    )
    world.write_text(f"<sdf><world>{sensors}</world></sdf>")
    with pytest.raises(RuntimeError, match="Gazebo contact sensor"):
        verifier._contact_topics(world)


@pytest.mark.parametrize("publisher_type, subscriber_type, subscribed, accepted", [
    ("gz.msgs.Contacts", "gz.msgs.Contacts", True, True),
    ("gz.msgs.StringMsg", "gz.msgs.Contacts", True, False),
    ("gz.msgs.Contacts", "gz.msgs.StringMsg", True, False),
    ("gz.msgs.Contacts", "gz.msgs.Contacts", False, False),
])
def test_contact_endpoint_requires_compatible_publisher_and_local_subscription(
    publisher_type, subscriber_type, subscribed, accepted,
):
    topic = "/contact/fixture"
    node = Mock()
    node.topic_info.return_value = (
        [SimpleNamespace(ctrl="publisher", msg_type_name=publisher_type)],
        [SimpleNamespace(ctrl="subscriber", msg_type_name=subscriber_type)],
    )
    node.subscribed_topics.return_value = [topic] if subscribed else []
    if accepted:
        assert verifier._verify_contact_endpoint(node, topic)["publisher_count"] == 1
    else:
        with pytest.raises(RuntimeError, match="contact sensor endpoint"):
            verifier._verify_contact_endpoint(node, topic)
