import csv
import json
from pathlib import Path
import re
import struct
import subprocess

ROOT = Path(__file__).resolve().parent
RUN = ROOT / "original_bridge_ust"


def jsonl(name):
    return [json.loads(line) for line in (RUN / name).read_text().splitlines()]


watchdog = jsonl("watchdog.jsonl")
supervisor = jsonl("supervisor.jsonl")
expired = next(row for row in watchdog if row["event"] == "watchdog_expired")
end = expired["monotonic_ns"]
last_refresh = max((row for row in watchdog if row["event"] == "lease_refresh"
                    and row["monotonic_ns"] <= end), key=lambda row: row["monotonic_ns"])
start = last_refresh["monotonic_ns"]
boot, = {row["boot_id"] for row in watchdog + supervisor}
assert expired["clock"] == "CLOCK_MONOTONIC"
trace, = RUN.glob("bridge-*.bin")
bridge_pid = int(trace.stem.split("-")[1])
ctf, = RUN.glob(f"ctf/ust/pid/parameter_bridg-{bridge_pid}-*")
metadata = subprocess.check_output(["strings", str(ctf / "metadata")], text=True)
assert 'name = "monotonic";' in metadata and "freq = 1000000000;" in metadata
bridge = [row for row in struct.iter_unpack("=5Q", trace.read_bytes()) if row[0]]
events = []
lower, upper = start - 250_000_000, end + 250_000_000
for row in watchdog + supervisor:
    if lower <= row["monotonic_ns"] <= upper:
        events.append((row["monotonic_ns"], row["pid"], row.get("tid"), row["event"],
                       row.get("sequence"), row.get("thread_cpu_ns"), row.get("sim_ns")))
for seq, stamp, tid, kind, cpu in bridge:
    if lower <= stamp <= upper:
        events.append((stamp, bridge_pid, tid, f"bridge_op_{kind}", seq, cpu, None))

takes = []
rmw_handle = None
log = subprocess.check_output(["babeltrace", "--clock-cycles", str(ctf)], text=True)
for line in log.splitlines():
    stamp = int(line.split("]", 1)[0][1:])
    if 'ros2:rcl_subscription_init:' in line and 'topic_name = "/cmd_vel"' in line:
        rmw_handle = re.search(r"rmw_subscription_handle = (0x[\dA-F]+)", line)[1]
    if "ros2:rmw_take:" in line and f"rmw_subscription_handle = {rmw_handle}," in line:
        if "taken = 1" in line:
            takes.append(stamp)
        if lower <= stamp <= upper:
            tid = int(re.search(r"vtid = (\d+)", line)[1])
            taken = "taken = 1" in line
            events.append((stamp, bridge_pid, tid, f"rmw_take_{taken}", None, None, None))
assert rmw_handle and takes
# Check the CTF cycle clock against independently recorded callback entry times.
# The same thread should enter its callback after a nearby successful take.
alignment = [min((row[1] - t for t in takes if t <= row[1]), default=10**18)
             for row in bridge if row[3] == 3 and lower <= row[1] <= upper]
assert alignment and min(alignment) <= 1_000_000
with (ROOT / "original_ust_timing.csv").open("x") as output:
    writer = csv.writer(output)
    writer.writerow(("monotonic_ns","pid","tid","event","sequence","thread_cpu_ns","sim_ns"))
    writer.writerows(sorted(events, key=lambda row: row[0]))
result = {
    "boot": boot,
    "bridge_pid": bridge_pid,
    "start_monotonic_ns": start,
    "expiry_monotonic_ns": end,
    "lease_gap_ms": (end - start) / 1e6,
    "watchdog_reported_age_ms": expired["command_age_ms"],
    "successful_rmw_takes_during_gap": sum(start < stamp < end for stamp in takes),
    "bridge_entries_during_gap": sum(start < row[1] < end and row[3] == 3 for row in bridge),
    "supervisor_publications_during_gap": [
        row["sequence"] for row in supervisor
        if row["event"] == "cmd_vel_publish_return" and start < row["monotonic_ns"] < end
    ],
    "nearby_ctf_rmw_take_to_diagnostic_callback_min_us": min(alignment) / 1e3,
}
(ROOT / "original_ust_timing.json").open("x").write(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
