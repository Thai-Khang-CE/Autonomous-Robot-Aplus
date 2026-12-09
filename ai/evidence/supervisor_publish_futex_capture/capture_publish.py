import json, os, pathlib, subprocess, sys, time

output = pathlib.Path(sys.argv[1])
run = subprocess.Popen([
    "/usr/bin/python3", "ai/scripts/verify_policy_navigation.py",
    "--phase", "preflight", "--verify-zero-arm",
    "--zero-arm-observation-seconds", "1.0", "--output", str(output),
])
trace_path = output / "supervisor.jsonl"
seen = 0
pending = {}
captured = False
while run.poll() is None:
    if trace_path.exists():
        lines = trace_path.read_text().splitlines()
        while seen < len(lines):
            row = json.loads(lines[seen])
            seen += 1
            sequence = row.get("sequence")
            if row.get("event") == "cmd_vel_publish_call":
                pending[sequence] = row
            elif row.get("event") == "cmd_vel_publish_return":
                pending.pop(sequence, None)
    now_ns = time.monotonic_ns()
    stalled = next((row for row in pending.values()
                    if now_ns - row["monotonic_ns"] >= 100_000_000), None)
    if stalled is not None and not captured:
        pid = stalled["pid"]
        identity = json.loads((output / "supervisor_identity.json").read_text())
        fields = pathlib.Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        task = pathlib.Path(f"/proc/{pid}/task/{stalled['tid']}")
        boot = pathlib.Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        if (pid != identity["pid"] or fields[19] != identity["start_ticks"]
                or boot != identity["boot"] or not task.exists()
                or stalled["boot_id"] != boot):
            raise RuntimeError("publish target identity failed verification")
        capture = {
            "trigger_monotonic_ns": now_ns, "boot_id": boot, "pid": pid,
            "start_ticks": fields[19], "tid": stalled["tid"],
            "publish_sequence": stalled["sequence"],
            "publish_call_monotonic_ns": stalled["monotonic_ns"],
            "wall_ms_pending": (now_ns-stalled["monotonic_ns"])/1e6,
            "process_state": fields[0],
            "wchan": task.joinpath("wchan").read_text().strip(),
            "syscall": task.joinpath("syscall").read_text().strip(),
        }
        (output / "capture_trigger.json").write_text(json.dumps(capture, indent=2))
        started = time.monotonic_ns()
        result = subprocess.run(
            ["/tmp/aplus-unwind.Xd2vNL/usr/bin/eu-stack", "-p", str(pid)],
            capture_output=True, text=True, timeout=2,
        )
        (output / "supervisor_native_stack.txt").write_text(result.stdout + result.stderr)
        capture.update(
            eu_stack_returncode=result.returncode,
            capture_elapsed_ms=(time.monotonic_ns()-started)/1e6,
        )
        (output / "capture_result.json").write_text(json.dumps(capture, indent=2))
        captured = True
    time.sleep(0.005)
if not trace_path.exists():
    raise RuntimeError("supervisor trace was never created")
(output / "supervisor_trace_observer.json").write_text(json.dumps({
    "trace_lines_seen": seen, "stack_captured": captured,
    "probe_exit": run.returncode,
}, indent=2))
print(json.dumps({"probe_exit": run.returncode, "stack_captured": captured}))
sys.exit(run.returncode)
