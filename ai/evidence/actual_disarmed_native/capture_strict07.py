#!/usr/bin/env python3
"""Single-run zero-only observer for supervisor /proc syscall and scheduling state."""
import json
import mmap
import struct
import os
from pathlib import Path
import subprocess
import sys
import time

repo = Path("/home/nvviet05/robot_aplus_ws/repo")
output = Path(sys.argv[1]).resolve()
output.mkdir(parents=True, exist_ok=True)
def version_command(arguments):
    try:
        result = subprocess.run(arguments, capture_output=True, text=True, timeout=5)
        return {"argv": arguments, "returncode": result.returncode,
                "stdout": result.stdout.strip(), "stderr": result.stderr.strip()}
    except Exception as exc:
        return {"argv": arguments, "error": repr(exc)}
(output / "observer_environment.json").write_text(json.dumps({
    "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
    "kernel_release": os.uname().release,
    "python": sys.version,
    "ros_distro": os.environ.get("ROS_DISTRO"),
    "rmw_implementation": os.environ.get("RMW_IMPLEMENTATION"),
    "ros_domain_id": os.environ.get("ROS_DOMAIN_ID"),
    "gazebo_partition": os.environ.get("GZ_PARTITION"),
    "discovery_range": os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE"),
    "trace_mode": os.environ.get("ROBOT_APLUS_TRACE_MODE"),
    "bridge_prefix": version_command(["ros2", "pkg", "prefix", "ros_gz_bridge"]),
    "gazebo_version": version_command(["gz", "sim", "--version"]),
}, indent=2) + "\n")
observer_boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
eu_stack = "/tmp/aplus-unwind.Xd2vNL/usr/bin/eu-stack"
helper_code = (
    "import os,sys; target=sys.stdin.readline().strip(); "
    "os.execv(sys.argv[1],[sys.argv[1],'-p',target])"
)
helper = subprocess.Popen(
    [sys.executable, "-c", helper_code, eu_stack],
    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
)
helper_stat = Path(f"/proc/{helper.pid}/stat").read_text().rsplit(")", 1)[1].split()
helper_start_ticks = helper_stat[19]
helper_status = Path(f"/proc/{helper.pid}/status").read_text().splitlines()
helper_uids = next(line for line in helper_status if line.startswith("Uid:")).split()[1:]
if any(int(uid) != os.getuid() for uid in helper_uids):
    helper.terminate()
    raise RuntimeError("ptrace helper UID does not match observer")
helper_identity = {
    "pid": helper.pid, "start_ticks": helper_start_ticks, "boot_id": observer_boot,
    "uid": os.getuid(), "executable": eu_stack,
}
(output / "ptracer_helper_identity.json").write_text(json.dumps(helper_identity, indent=2) + "\n")
child_env = os.environ.copy()
child_env.update({
    "ROBOT_APLUS_DIAGNOSTIC_PTRACER_PID": str(helper.pid),
    "ROBOT_APLUS_DIAGNOSTIC_PTRACER_START_TICKS": helper_start_ticks,
    "ROBOT_APLUS_DIAGNOSTIC_PTRACER_BOOT_ID": observer_boot,
})
child_env["APLUS_DIRECT_PUBLISH_STATE"] = str(output / "publish_state.bin")
child_env["PYTHONPATH"] = str(repo / "ai/evidence/actual_disarmed_native/diagnostic") + ":" + child_env.get("PYTHONPATH", "")
child = subprocess.Popen([
    "/usr/bin/python3", "ai/scripts/verify_policy_navigation.py",
    "--phase", "preflight", "--verify-zero-arm", "--zero-arm-observation-seconds", "1.0", "--output", str(output),
], cwd=repo, env=child_env)
trace_path = output / "supervisor.jsonl"
identity_path = output / "supervisor_identity.json"
boot_path = Path("/proc/sys/kernel/random/boot_id")
observer_boot = boot_path.read_text().strip()
samples_path = output / "supervisor_proc_timeline.jsonl"
trigger_path = output / "proc_wait_capture.json"
interval_ns = 10_000_000
FUTEX_CAPTURE_THRESHOLD_MS = 50.0
trace_offset = 0
trace_partial = b""
seen_events = []
pending_publish = {}
active_timers = {}
identity = None
direct_shared = None
target_tid = None
target_gone = False
target_unreadable = False
proc_read_error_recorded = False
proc_read_error_count = 0
native_stack_capture = None
futex_since_ns = None
private_futex_key = None
last_class = None
triggered = False
sample_count = 0
sample_cost_ns = []
sample_start_ns = []
run_start_ns = time.monotonic_ns()
observer_error = None

def parse_stat(raw):
    fields = raw.rsplit(")", 1)[1].split()
    return {"state": fields[0], "start_ticks": fields[19],
            "utime_ticks": int(fields[11]), "stime_ticks": int(fields[12])}

def read_proc_thread(pid, tid):
    base = Path(f"/proc/{pid}/task/{tid}")
    stat = parse_stat(Path(f"/proc/{pid}/stat").read_text())
    task_stat = parse_stat((base / "stat").read_text())
    return {
        "tid": tid,
        "process_state": stat["state"],
        "thread_state": task_stat["state"],
        "wchan": (base / "wchan").read_text().strip(),
        "syscall": (base / "syscall").read_text().strip(),
        "schedstat": (base / "schedstat").read_text().split(),
        "utime_ticks": task_stat["utime_ticks"],
        "stime_ticks": task_stat["stime_ticks"],
    }

def add_trace_rows():
    global trace_offset, trace_partial
    if not trace_path.exists():
        return
    with trace_path.open("rb") as stream:
        stream.seek(trace_offset)
        chunk = stream.read()
        trace_offset = stream.tell()
    if not chunk:
        return
    parts = (trace_partial + chunk).split(b"\n")
    trace_partial = parts.pop()
    for raw in parts:
        if not raw:
            continue
        row = json.loads(raw)
        seen_events.append(row)
        event = row.get("event")
        seq = row.get("sequence")
        if event == "cmd_vel_publish_call":
            pending_publish[seq] = row
        elif event == "cmd_vel_publish_return":
            pending_publish.pop(seq, None)
        elif event == "timer_start":
            active_timers[seq] = row
        elif event == "timer_end":
            active_timers.pop(seq, None)

def current_pending(now_ns):
    pending = [(now_ns - int(row["monotonic_ns"]), seq, row)
               for seq, row in pending_publish.items()]
    return max(pending, default=None, key=lambda item: item[0])

try:
    with samples_path.open("x", encoding="utf-8", buffering=1) as samples:
        while child.poll() is None:
            loop_start = time.monotonic_ns()
            add_trace_rows()
            if identity is None and identity_path.exists():
                identity = json.loads(identity_path.read_text())
                pid = int(identity["pid"])
                proc_stat = parse_stat(Path(f"/proc/{pid}/stat").read_text())
                if (identity["boot"] != observer_boot
                        or proc_stat["start_ticks"] != identity["start_ticks"]):
                    raise RuntimeError("supervisor PID/start-time/boot identity mismatch")
                target_tid = pid
            if target_tid is not None:
                try:
                    current_stat = parse_stat(Path(f"/proc/{identity['pid']}/stat").read_text())
                    if current_stat["start_ticks"] != identity["start_ticks"]:
                        raise ProcessLookupError("supervisor PID start time changed")
                    proc = read_proc_thread(int(identity["pid"]), target_tid)
                except OSError as exc:
                    if isinstance(exc, (FileNotFoundError, ProcessLookupError)):
                        target_gone = True
                    elif isinstance(exc, PermissionError):
                        target_unreadable = True
                    if not proc_read_error_recorded:
                        samples.write(json.dumps({
                            "event": "proc_read_error", "monotonic_ns": time.monotonic_ns(),
                            "boot_id": observer_boot, "pid": identity["pid"],
                            "start_ticks": identity["start_ticks"], "tid": target_tid,
                            "target_gone": target_gone, "target_unreadable": target_unreadable,
                            "error_type": type(exc).__name__, "error": str(exc),
                            "child_exit": child.poll(),
                        }, separators=(",", ":")) + "\n")
                        proc_read_error_recorded = True
                        proc_read_error_count += 1
                    if child.poll() is not None:
                        break
                    time.sleep(interval_ns / 1e9)
                    continue
                now_ns = time.monotonic_ns()
                syscall_parts = proc["syscall"].split()
                syscall_nr = None
                if syscall_parts and syscall_parts[0].isdigit():
                    syscall_nr = int(syscall_parts[0])
                futex_operation_value = None
                if syscall_nr == 202 and len(syscall_parts) > 2:
                    try:
                        futex_operation_value = int(syscall_parts[2], 16)
                    except ValueError:
                        pass
                is_futex_wait = (
                    "futex" in proc["wchan"].lower()
                    or (syscall_nr == 202 and len(syscall_parts) > 2
                        and futex_operation_value is not None
                        and (futex_operation_value & 0x7f) in (0, 9))
                )
                observed_private_futex_key = None
                if (syscall_nr == 202 and len(syscall_parts) > 1
                        and futex_operation_value == 0x80):
                    observed_private_futex_key = (
                        syscall_parts[1], futex_operation_value
                    )
                if observed_private_futex_key is None:
                    futex_since_ns = None
                    private_futex_key = None
                elif observed_private_futex_key != private_futex_key:
                    futex_since_ns = now_ns
                    private_futex_key = observed_private_futex_key
                pending = current_pending(now_ns)
                active_timer = max(
                    (row for row in active_timers.values()),
                    default=None, key=lambda row: int(row["monotonic_ns"]),
                )
                futex_ms = ((now_ns - futex_since_ns) / 1e6
                            if futex_since_ns is not None else 0.0)
                pending_ms = (pending[0] / 1e6 if pending else 0.0)
                timer_ms = ((now_ns - int(active_timer["monotonic_ns"])) / 1e6
                            if active_timer else 0.0)
                classification = (
                    "futex_wait" if is_futex_wait else
                    "runnable" if proc["thread_state"] == "R" else
                    "other_sleep" if proc["thread_state"] in ("S", "D") else
                    "unknown"
                )
                record = {
                    "clock": "CLOCK_MONOTONIC", "monotonic_ns": now_ns, "utc_epoch_ns": time.time_ns(),
                    "boot_id": observer_boot, "pid": identity["pid"],
                    "start_ticks": identity["start_ticks"], "tid": target_tid,
                    "classification": classification, **proc,
                    "pending_publish_ms": round(pending_ms, 3),
                    "pending_publish_sequence": pending[1] if pending else None,
                    "active_timer_ms": round(timer_ms, 3),
                    "futex_wait_observed_ms": round(futex_ms, 3),
                    "private_futex_key": private_futex_key,
                    "capture_threshold_ms": FUTEX_CAPTURE_THRESHOLD_MS,
                    "trace_event_count": len(seen_events),
                }
                samples.write(json.dumps(record, separators=(",", ":")) + "\n")
                sample_count += 1
                if classification != last_class:
                    sample_start_ns.append({
                        "monotonic_ns": now_ns, "classification": classification,
                        "wchan": proc["wchan"], "syscall": proc["syscall"],
                        "pending_publish_sequence": record["pending_publish_sequence"],
                        "active_timer_sequence": (
                            active_timer.get("sequence") if active_timer else None
                        ),
                    })
                    last_class = classification
                if direct_shared is None and (output / "publish_state.bin").exists():
                    direct_file = (output / "publish_state.bin").open("rb")
                    if (output / "publish_state.bin").stat().st_size == 32:
                        direct_shared = mmap.mmap(direct_file.fileno(),32,access=mmap.ACCESS_READ)
                direct_state = None
                if direct_shared is not None:
                    direct_pid,direct_seq,direct_begin,direct_end=struct.unpack_from("QQQQ",direct_shared)
                    if direct_pid == int(identity["pid"]) and direct_begin and not direct_end:
                        direct_state=dict(pid=direct_pid,sequence=direct_seq,started_ns=direct_begin,observed_ns=now_ns)
                pending_trigger = direct_state is not None and now_ns-direct_state["started_ns"] >= 50_000_000
                callback_trigger = active_timer is not None and timer_ms >= 100.0
                private_futex_trigger = (
                    private_futex_key is not None
                    and futex_ms >= FUTEX_CAPTURE_THRESHOLD_MS
                )
                if not triggered and pending_trigger:
                    pid = int(identity["pid"])
                    stack_started_ns = time.monotonic_ns()
                    try:
                        helper.stdin.write(str(pid) + "\n")
                        helper.stdin.flush()
                        helper.stdin.close()
                        helper.wait(timeout=6)
                        stack_stdout = helper.stdout.read()
                        stack_stderr = helper.stderr.read()
                        native_stack_capture = {
                            "exit_code": helper.returncode,
                            "elapsed_ms": (time.monotonic_ns() - stack_started_ns) / 1e6,
                            "stdout": stack_stdout,
                            "stderr": stack_stderr,
                        }
                    except Exception as exc:
                        native_stack_capture = {
                            "exit_code": helper.poll(),
                            "elapsed_ms": (time.monotonic_ns() - stack_started_ns) / 1e6,
                            "error_type": type(exc).__name__, "error": str(exc),
                        }
                    tasks = []
                    for task_path in sorted(Path(f"/proc/{pid}/task").iterdir(),
                                            key=lambda path: int(path.name)):
                        tid = int(task_path.name)
                        try:
                            tasks.append(read_proc_thread(pid, tid))
                        except (OSError, ValueError) as exc:
                            tasks.append({"tid": tid, "read_error": repr(exc)})
                    futex_address = None
                    futex_op = None
                    if syscall_nr == 202 and len(syscall_parts) > 2:
                        try:
                            futex_address = int(syscall_parts[1], 16)
                            futex_op = int(syscall_parts[2], 16)
                        except ValueError:
                            pass
                    mapped_region = None
                    if futex_address is not None:
                        for line in Path(f"/proc/{pid}/maps").read_text().splitlines():
                            bounds = line.split(None, 1)[0].split("-")
                            if int(bounds[0], 16) <= futex_address < int(bounds[1], 16):
                                mapped_region = line
                                break
                    kernel_stack = None
                    try:
                        kernel_stack = Path(
                            f"/proc/{pid}/task/{target_tid}/stack"
                        ).read_text()
                    except OSError as exc:
                        kernel_stack = f"UNAVAILABLE: {type(exc).__name__}: {exc}"
                    capture = {
                        "trigger": (
                            "direct_publish_pending_50ms" if pending_trigger
                            else "futex_wait_private_50ms"
                        ),
                        "capture_monotonic_ns": now_ns, "capture_utc_epoch_ns": time.time_ns(),
                        "clock": "CLOCK_MONOTONIC", "boot_id": observer_boot,
                        "pid": pid, "start_ticks": identity["start_ticks"],
                        "tid": target_tid,
                        "publisher_gid": identity.get("gid"),
                        "direct_publish_state": direct_state,
                        "pending_publish_sequence": pending[1] if pending else None,
                        "pending_publish_call_event": pending[2] if pending else None,
                        "active_timer_event": active_timer,
                        "thread_state": proc["thread_state"],
                        "wchan": proc["wchan"], "syscall": proc["syscall"],
                        "syscall_number": syscall_nr,
                        "futex_address": hex(futex_address) if futex_address is not None else None,
                        "futex_operation": hex(futex_op) if futex_op is not None else None,
                        "futex_mapping": mapped_region,
                        "kernel_stack": kernel_stack,
                        "native_stack": native_stack_capture,
                        "ptracer_helper_identity": helper_identity,
                        "threads_at_capture": tasks,
                        "trace_events_observed": len(seen_events),
                        "observer_elapsed_s": (now_ns-run_start_ns)/1e9,
                    }
                    trigger_path.write_text(json.dumps(capture, indent=2) + "\n")
                    triggered = True
            elapsed = time.monotonic_ns() - loop_start
            sample_cost_ns.append(elapsed)
            time.sleep(max(0.0, (interval_ns - elapsed) / 1e9))
        add_trace_rows()
except Exception as exc:
    observer_error = repr(exc)
finally:
    summary = {
        "probe_exit": child.poll(),
        "observer_error": observer_error,
        "clock": "CLOCK_MONOTONIC",
        "boot_id": observer_boot,
        "identity": identity,
        "target_tid": target_tid,
        "target_gone": target_gone,
        "target_unreadable": target_unreadable,
        "capture_threshold_ms": FUTEX_CAPTURE_THRESHOLD_MS,
        "proc_read_error_count": proc_read_error_count,
        "ptracer_helper_identity": helper_identity,
        "native_stack_captured": native_stack_capture is not None,
        "native_stack_capture": native_stack_capture,
        "samples": sample_count,
        "sample_cost_ms_p50": (
            sorted(sample_cost_ns)[len(sample_cost_ns)//2]/1e6 if sample_cost_ns else None
        ),
        "sample_cost_ms_p95": (
            sorted(sample_cost_ns)[int(len(sample_cost_ns)*0.95)]/1e6 if sample_cost_ns else None
        ),
        "classification_transitions": sample_start_ns,
        "trace_events_observed": len(seen_events),
        "futex_or_publish_stall_triggered": triggered,
        "capture_path": str(trigger_path) if triggered else None,
        "observer_wall_s": (time.monotonic_ns()-run_start_ns)/1e9, "observer_end_utc_epoch_ns": time.time_ns(),
    }
    (output / "proc_observer_summary.json").write_text(
        json.dumps(summary, indent=2) + "\n"
    )
    if helper.poll() is None:
        helper.terminate()
        try:
            helper.wait(timeout=1)
        except subprocess.TimeoutExpired:
            helper.kill()
            helper.wait()
    if child.poll() is None:
        child.send_signal(2)
        try:
            child.wait(timeout=8)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
    if not trace_path.exists():
        summary["trace_missing"] = True
    print(json.dumps(summary, indent=2))
    if observer_error:
        sys.exit(2)
    sys.exit(child.returncode or 0)
