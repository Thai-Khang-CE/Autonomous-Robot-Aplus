"""Capture an outstanding command bridge gap during a disarmed worker startup.

The monitor is a parent of the probe (and ancestor of the bridge). It can
exec eu-stack on the verified child without changing host ptrace policy.
"""
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
from time import monotonic_ns, sleep

out = Path(sys.argv[1])
preflight = Path(sys.argv[2])
boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
stack = "/tmp/aplus-unwind.Xd2vNL/usr/bin/eu-stack"
row_struct = struct.Struct("=5Q")
with (out / "probe.log").open("x") as log:
    trial = subprocess.Popen(
        ["timeout", "-k", "6s", "-s", "INT", "85s", sys.executable,
         "ai/scripts/verify_policy_navigation.py", "--phase", "policy_readiness",
         "--algorithm", "sac",
         "--checkpoint", "/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/sac/extended_seed0/final_model.zip",
         "--expected-sha256", "9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54",
         "--preflight", str(preflight), "--output", str(out)],
        stdout=log, stderr=subprocess.STDOUT,
    )

def status(pid):
    fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    return {"state": fields[0], "parent": int(fields[1]), "start_ticks": fields[19]}

def bridge_identity(pid):
    info = status(pid)
    exe = Path(f"/proc/{pid}/exe").resolve()
    if (exe.name != "parameter_bridge" or "/bridge_diagnostic/install/" not in str(exe)):
        raise RuntimeError("trace PID did not identify diagnostic bridge")
    for _ in range(8):
        ancestor = info["parent"]
        if ancestor == trial.pid:
            return status(pid)
        info = status(ancestor)
    raise RuntimeError("bridge PID is not a descendant of this probe")

offset = 0
latest = None
bridge_path = None
bridge_pid = None
identity = None
launch_marker = out / "worker.log.lifecycle.jsonl"
trace_path = out / "supervisor.jsonl"
while trial.poll() is None:
    if bridge_path is None:
        paths = list(out.glob("bridge-*.bin"))
        if len(paths) == 1:
            bridge_path = paths[0]
            bridge_pid = int(bridge_path.stem.split("-")[-1])
            identity = bridge_identity(bridge_pid)
    if bridge_path is not None:
        with bridge_path.open("rb") as file:
            file.seek(offset)
            read = file.read(25600)
        for row in row_struct.iter_unpack(read):
            if row[0] == 0 or row[1] == 0:
                break
            offset += row_struct.size
            if row[3] == 3:
                latest = row
        now = monotonic_ns()
        if (latest is not None and now - latest[1] >= 150_000_000
                and launch_marker.exists() and trace_path.exists()):
            lifecycle = (out / "launch.log.lifecycle.jsonl").read_text()
            if "stop_requested" not in lifecycle:
                with trace_path.open("rb") as stream:
                    stream.seek(max(0, trace_path.stat().st_size - 65536))
                    tail = stream.read().splitlines()[1:]
                returns = []
                for line in tail:
                    try:
                        row = json.loads(line)
                    except ValueError:
                        continue
                    if (row["event"] == "cmd_vel_publish_return" and row["boot_id"] == boot
                            and row["publish_started_ns"] > latest[1] and row["publish_finished_ns"] < now):
                        returns.append(row)
                if len(returns) >= 2:
                    current = bridge_identity(bridge_pid)
                    if current["start_ticks"] != identity["start_ticks"]:
                        raise RuntimeError("bridge PID was reused")
                    samples = []
                    for task in Path(f"/proc/{bridge_pid}/task").iterdir():
                        try:
                            samples.append({"tid": int(task.name), "comm": (task/"comm").read_text().strip(),
                                            "wchan": (task/"wchan").read_text().strip(),
                                            "syscall": (task/"syscall").read_text().strip()})
                        except OSError:
                            continue
                    evidence = {"boot_id": boot, "pid": bridge_pid, "identity": current,
                                "trigger_monotonic_ns": now, "last_callback": latest,
                                "publish_returns_during_gap": returns, "task_samples": samples}
                    (out/"bridge_wait_trigger.json").write_text(json.dumps(evidence,indent=2))
                    with (out/"bridge_maps.txt").open("x") as maps:
                        maps.write(Path(f"/proc/{bridge_pid}/maps").read_text())
                    dst = os.open(out/"bridge_native_stack.txt", os.O_CREAT|os.O_EXCL|os.O_WRONLY, 0o600)
                    os.dup2(dst, 1)
                    os.dup2(dst, 2)
                    os.close(dst)
                    os.execv(stack, [stack, "-p", str(bridge_pid)])
    sleep(0.008)

(out/"probe_exit.txt").write_text(str(trial.returncode) + "\n")
raise SystemExit(trial.returncode)
