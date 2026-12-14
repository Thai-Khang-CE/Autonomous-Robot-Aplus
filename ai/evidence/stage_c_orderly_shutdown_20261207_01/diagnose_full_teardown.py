"""Capture mapped code before Nav2 cleanup and stage-level heartbeat timings."""
import json
import os
from pathlib import Path
import resource
import subprocess
import time

import verify_stage_c_navigation_prearm as fixture
from robot_aplus_rl import independent_abort
from verify_stage_c_world_readiness import _process_group_members

launch_proc = subprocess.Popen
stop_process_group = fixture._stop_process_group
heartbeat_trace = []
output = Path(os.environ["APLUS_DIAGNOSTIC_OUTPUT"])


def launch(*args, **kwargs):
    command = args[0] if args else kwargs.get("args", ())
    if isinstance(command, list) and command[:4] == [
        "ros2", "launch", "robot_aplus_simulation", "stage_c_nav2.launch.py",
    ]:
        kwargs["cwd"] = os.environ["APLUS_NAV2_COREDUMP_DIRECTORY"]
    return launch_proc(*args, **kwargs)


def stop_with_mapping(process, path, **kwargs):
    try:
        if path.name == "nav2.cleanup.json":
            for member in _process_group_members(process.pid):
                if not member["command_line"] or not member["command_line"][0].endswith(
                    "/component_container_isolated"
                ):
                    continue
                process_path = Path("/proc") / str(member["pid"])
                maps = (process_path / "maps").read_text()
                (path.parent / "pre_teardown_container.maps").write_text(maps)
    finally:
        stop_process_group(process, path, **kwargs)


def trace_heartbeat_write(path, value, *, durable=True):
    if durable:
        raise AssertionError("diagnosis is restricted to the live heartbeat")
    temporary = path.with_name(path.name + f".{os.getpid()}.{time.monotonic_ns()}.tmp")
    stamps = []
    def stamp():
        stamps.append((time.monotonic_ns(), time.thread_time_ns()))
    stamp()
    with temporary.open("x", encoding="utf-8") as stream:
        stamp()
        json.dump(value, stream, separators=(",", ":"))
        stamp()
        stream.flush()
        stamp()
    stamp()
    os.replace(temporary, path)
    stamp()
    heartbeat_trace.append({"sequence": value["sequence"], "stamps_wall_cpu_ns": stamps})


subprocess.Popen = launch
fixture._stop_process_group = stop_with_mapping
independent_abort.write_json_atomic = trace_heartbeat_write
resource.setrlimit(resource.RLIMIT_CORE, (1024**3, 1024**3))
fixture.OBSERVE_S = 15.0
try:
    fixture.main()
finally:
    if output.exists():
        with (output / "heartbeat_write_steps.jsonl").open("x") as stream:
            stream.writelines(json.dumps(item) + "\n" for item in heartbeat_trace)
