from robot_aplus_rl.command_owner_identity import is_authorized_endpoint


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
