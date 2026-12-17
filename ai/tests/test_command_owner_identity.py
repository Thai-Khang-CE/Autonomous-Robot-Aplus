from robot_aplus_rl.command_owner_identity import (
    is_authorized_endpoint,
    is_authorized_policy_endpoint,
)


def endpoint(**fields):
    return dict(node="command_safety_supervisor", namespace="/",
                type="geometry_msgs/msg/Twist", gid="01"*16, **fields)


def test_owner_requires_current_gid_and_complete_metadata():
    current = endpoint()
    assert is_authorized_endpoint([current], "01"*16)
    assert not is_authorized_endpoint([current], "02"*16)
    assert not is_authorized_endpoint([], "01"*16)
    assert not is_authorized_endpoint([current, current], "01"*16)
    for field, value in (("node", "_NODE_NAME_UNKNOWN_"), ("node", "rogue"),
                         ("namespace", "/other"), ("type", "std_msgs/msg/String")):
        assert not is_authorized_endpoint([{**current, field: value}], "01"*16)



def test_stale_process_record_cannot_authorize_current_endpoint():
    import os
    from robot_aplus_rl.command_owner_identity import process_identity, is_current_process
    pid = os.getpid()
    current = process_identity(pid)
    assert is_current_process(pid, current)
    assert not is_current_process(pid, {**current, "start_ticks": "0"})
    assert not is_current_process(pid, {**current, "boot": "earlier-boot"})
    assert not is_current_process(2147483647, current)


def test_policy_endpoint_must_match_worker_gid_not_supervisor_gid():
    worker_gid = "03" * 16
    supervisor_gid = "04" * 16
    worker_endpoint = {
        "node": "policy_worker",
        "namespace": "/",
        "type": "geometry_msgs/msg/TwistStamped",
        "gid": worker_gid,
    }

    assert is_authorized_policy_endpoint([worker_endpoint], worker_gid)
    assert not is_authorized_policy_endpoint([worker_endpoint], supervisor_gid)
    assert not is_authorized_policy_endpoint([worker_endpoint, worker_endpoint], worker_gid)
    assert not is_authorized_policy_endpoint(
        [{**worker_endpoint, "node": "rogue"}], worker_gid
    )
