"""Verify child wait receipts and trace queue drainage independently of Gazebo."""
from contextlib import ExitStack
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

pytest.importorskip("rclpy")
SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "verify_gazebo_command_path.py"
spec = importlib.util.spec_from_file_location("command_path_lifecycle", SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_child_shutdown_records_actual_wait_result(tmp_path):
    ready = tmp_path / "ready"
    program = (
        "import signal,sys,time,pathlib;"
        "signal.signal(signal.SIGINT,lambda *_:sys.exit(0));"
        f"pathlib.Path({str(ready)!r}).write_text('ready');"
        "time.sleep(30)"
    )
    with ExitStack() as stack:
        child = module.process(stack, tmp_path / "child.log", sys.executable, "-c", program)
        deadline = time.monotonic() + 3
        while not ready.exists() and time.monotonic() < deadline:
            time.sleep(.01)
        assert ready.exists()
    events = [json.loads(x) for x in (tmp_path / "child.log.lifecycle.jsonl").read_text().splitlines()]
    assert child.returncode == 0
    assert [x["event"] for x in events] == [
        "started", "stop_requested", "signal_sent", "grace_started",
        "wait_returned", "cleanup_complete"]
    assert events[2]["signal"] == "SIGINT"
    grace, = [event for event in events if event["event"] == "grace_started"]
    assert grace["grace_deadline_monotonic_ns"] - grace["grace_started_monotonic_ns"] == 7_000_000_000
    assert events[2]["monotonic_ns"] <= grace["grace_started_monotonic_ns"]
    assert events[0]["members"][0]["pgid"] == child.pid
    assert events[0]["members"][0]["sid"] == child.pid
    assert events[-1]["returncode"] == 0
    assert not events[-1]["members"]


def test_forced_shutdown_is_not_reported_as_graceful(tmp_path):
    ready = tmp_path / "ready"
    program = (
        "import signal,time,pathlib;"
        "signal.signal(signal.SIGINT,signal.SIG_IGN);"
        f"pathlib.Path({str(ready)!r}).write_text('ready');"
        "time.sleep(30)"
    )
    with ExitStack() as stack:
        child = module.process(stack, tmp_path / "forced.log", sys.executable, "-c", program)
        deadline = time.monotonic() + 3
        while not ready.exists() and time.monotonic() < deadline:
            time.sleep(.01)
        assert ready.exists()
    events = [json.loads(x) for x in (tmp_path / "forced.log.lifecycle.jsonl").read_text().splitlines()]
    assert child.returncode == -signal.SIGKILL
    assert any(x["event"] == "pre_escalation_snapshot" for x in events)
    timeout, = [x for x in events if x["event"] == "wait_timeout"]
    grace, = [x for x in events if x["event"] == "grace_started"]
    assert timeout["grace_deadline_monotonic_ns"] == grace["grace_deadline_monotonic_ns"]
    assert timeout["deadline_overrun_before_signal_ns"] >= 0
    assert [x["signal"] for x in events if x["event"] == "signal_sent"] == ["SIGINT", "SIGKILL"]
    assert events[-1]["returncode"] == -signal.SIGKILL


def test_python_trace_close_drains_all_queued_records(tmp_path):
    trace = tmp_path / "trace.jsonl"
    source = Path(__file__).resolve().parents[1] / "src/robot_aplus_rl/command_trace.py"
    program = (
        "import importlib.util;"
        f"s=importlib.util.spec_from_file_location('trace',{str(source)!r});"
        "m=importlib.util.module_from_spec(s);s.loader.exec_module(m);"
        "[m.trace_event('sample',sequence=i) for i in range(500)];m.trace_close()"
    )
    result = subprocess.run([sys.executable, "-c", program], timeout=8,
                            env={**os.environ, "ROBOT_APLUS_TRACE_PATH": str(trace)})
    assert result.returncode == 0
    rows = [json.loads(x) for x in trace.read_text().splitlines()]
    summary = json.loads(Path(str(trace) + ".summary.json").read_text())
    assert len(rows) == summary["written"] == 500
    assert summary["completed"] and summary["error"] is None and summary["dropped"] == 0
    assert [x["sequence"] for x in rows] == list(range(500))


def test_parent_exit_does_not_hide_a_surviving_group_member(tmp_path):
    ready = tmp_path / "descendant_ready"
    program = "\n".join([
        "import os,signal,sys,time,pathlib",
        "signal.signal(signal.SIGINT,lambda *_:sys.exit(0))",
        "if os.fork() == 0:",
        "    signal.signal(signal.SIGINT,signal.SIG_IGN)",
        f"    pathlib.Path({str(ready)!r}).write_text(str(os.getpid()))",
        "    time.sleep(30)",
        "else:",
        "    time.sleep(30)",
    ])
    with ExitStack() as stack:
        child = module.process(stack, tmp_path / "group.log", sys.executable, "-c", program)
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if ready.exists() and ready.read_text().strip().isdigit():
                break
            time.sleep(.01)
        assert ready.exists() and ready.read_text().strip().isdigit()
        descendant = int(ready.read_text())
    events = [json.loads(x) for x in (tmp_path / "group.log.lifecycle.jsonl").read_text().splitlines()]
    assert child.returncode == 0
    timeout, = [x for x in events if x["event"] == "wait_timeout"]
    assert any(x["pid"] == descendant and x["state"] != "Z" for x in timeout["members"])
    assert [x["signal"] for x in events if x["event"] == "signal_sent"] == ["SIGINT", "SIGKILL"]
    assert events[-1]["returncode"] == 0 and not events[-1]["active_members"]


def test_verified_timeout_child_owns_graceful_signal_forwarding(tmp_path):
    receiver = tmp_path / "receiver.py"
    received = tmp_path / "received"
    ready = tmp_path / "ready"
    receiver.write_text("\n".join([
        "import signal,time,pathlib,sys",
        f"def handle(*_): pathlib.Path({str(received)!r}).write_text('one');sys.exit(0)",
        "signal.signal(signal.SIGINT,handle)",
        f"pathlib.Path({str(ready)!r}).write_text('ready')",
        "time.sleep(30)",
    ]))
    owner = tmp_path / "owner.py"
    owner.write_text("\n".join([
        "import os,signal,subprocess,sys,time",
        f"child=subprocess.Popen([sys.executable,{str(receiver)!r}])",
        "signal.signal(signal.SIGINT,lambda *_:os.kill(child.pid,signal.SIGINT))",
        "sys.exit(child.wait())",
    ]))
    with ExitStack() as stack:
        child = module.process(stack, tmp_path / "owner.log", "timeout", "-k", "6s", "-s", "INT", "30s",
                               sys.executable, str(owner), shutdown_command=(sys.executable, str(owner)))
        deadline = time.monotonic() + 4
        while not ready.exists() and time.monotonic() < deadline:
            time.sleep(.01)
        assert ready.exists()
    events = [json.loads(x) for x in (tmp_path / "owner.log.lifecycle.jsonl").read_text().splitlines()]
    signal_event, = [x for x in events if x["event"] == "signal_sent"]
    assert signal_event["scope"] == "launch_owner" and signal_event["signal"] == "SIGINT"
    assert signal_event["target_pid"] != child.pid
    assert child.returncode == 0 and received.read_text() == "one"
    assert not events[-1]["members"]


def test_unverified_shutdown_command_never_receives_graceful_signal(tmp_path):
    ready = tmp_path / "ready"
    program = f"import pathlib,time;pathlib.Path({str(ready)!r}).write_text('ready');time.sleep(30)"
    with ExitStack() as stack:
        child = module.process(stack, tmp_path / "unknown.log", "timeout", "30s", sys.executable, "-c", program,
                               shutdown_command=("/unverified/owner",))
        deadline = time.monotonic() + 3
        while not ready.exists() and time.monotonic() < deadline:
            time.sleep(.01)
        assert ready.exists()
    events = [json.loads(x) for x in (tmp_path / "unknown.log.lifecycle.jsonl").read_text().splitlines()]
    assert any(x["event"] == "shutdown_owner_unverified" for x in events)
    assert [x["signal"] for x in events if x["event"] == "signal_sent"] == ["SIGKILL"]
    assert child.returncode == -signal.SIGKILL and not events[-1]["active_members"]


def test_ambiguous_shutdown_owners_are_rejected(tmp_path):
    owner = tmp_path / "ambiguous.py"
    owner.write_text("\n".join([
        "import os,pathlib,time",
        "for index in range(2):",
        "    if os.fork()==0:",
        f"        pathlib.Path({str(tmp_path)!r},'ready_'+str(index)).write_text('ready')",
        "        time.sleep(30)",
        "        os._exit(0)",
        "time.sleep(30)",
    ]))
    with ExitStack() as stack:
        child = module.process(stack, tmp_path / "ambiguous.log", sys.executable, str(owner),
                               shutdown_command=(sys.executable, str(owner)))
        deadline = time.monotonic() + 3
        while len(list(tmp_path.glob("ready_*"))) != 2 and time.monotonic() < deadline:
            time.sleep(.01)
        assert len(list(tmp_path.glob("ready_*"))) == 2
    events = [json.loads(x) for x in (tmp_path / "ambiguous.log.lifecycle.jsonl").read_text().splitlines()]
    rejection, = [x for x in events if x["event"] == "shutdown_owner_unverified"]
    assert rejection["reason"] == "expected one shutdown owner, observed 2"
    assert [x["signal"] for x in events if x["event"] == "signal_sent"] == ["SIGKILL"]
    assert child.returncode == -signal.SIGKILL and not events[-1]["active_members"]


@pytest.mark.parametrize("fault", ["boot", "parent", "session", "start_time"])
def test_changed_shutdown_identity_cannot_receive_pidfd_signal(tmp_path, monkeypatch, fault):
    ready = tmp_path / "ready"
    owner = tmp_path / "identity_owner.py"
    owner.write_text("\n".join([
        "import pathlib,signal,sys,time",
        "signal.signal(signal.SIGINT,lambda *_:sys.exit(0))",
        f"pathlib.Path({str(ready)!r}).write_text('ready')",
        "time.sleep(30)",
    ]))
    with ExitStack() as stack:
        child = module.process(stack, tmp_path / "identity.log", "timeout", "30s", sys.executable, str(owner),
                               shutdown_command=(sys.executable, str(owner)))
        deadline = time.monotonic() + 3
        while not ready.exists() and time.monotonic() < deadline:
            time.sleep(.01)
        assert ready.exists()
        actual_members = module._group_members
        calls = 0
        def changed_members(pgid):
            nonlocal calls
            calls += 1
            members = actual_members(pgid)
            for member in members:
                if member["ppid"] == child.pid:
                    if fault == "parent":
                        member["ppid"] += 1
                    elif fault == "session":
                        member["sid"] += 1
                    elif fault == "start_time" and calls >= 2:
                        member["start_ticks"] = str(int(member["start_ticks"]) + 1)
            return members
        with monkeypatch.context() as changes:
            changes.setattr(module, "_group_members", changed_members)
            if fault == "boot":
                changes.setattr(child, "_shutdown_boot_id", "previous-boot")
            def reject_signal(*_):
                raise AssertionError("signal attempted with invalid shutdown identity")
            changes.setattr(module.signal, "pidfd_send_signal", reject_signal)
            module._signal_shutdown(child)
        events = [json.loads(x) for x in (tmp_path / "identity.log.lifecycle.jsonl").read_text().splitlines()]
        assert any(x["event"] == "shutdown_owner_unverified" for x in events)
        assert not any(x["event"] == "signal_sent" for x in events)
    assert child.returncode == 0


def test_failed_server_stop_still_reaps_child_and_reports_failure(tmp_path):
    def unavailable():
        raise TimeoutError("service unavailable")

    with pytest.raises(RuntimeError, match="fixture server shutdown failed"):
        with ExitStack() as stack:
            child = module.process(stack, tmp_path / "server.log", "/bin/sleep", "30")
            child._stop_fixture_server = unavailable
    events = [json.loads(line) for line in
              (tmp_path / "server.log.lifecycle.jsonl").read_text().splitlines()]
    assert any(event["event"] == "fixture_server_stop_failed" for event in events)
    assert any(event["event"] == "signal_sent" for event in events)
    assert events[-1]["event"] == "cleanup_complete"
    assert events[-1]["members"] == []
    grace, = [event for event in events if event["event"] == "grace_started"]
    assert grace["grace_deadline_monotonic_ns"] - grace["cooperative_start_ns"] == 7_000_000_000
