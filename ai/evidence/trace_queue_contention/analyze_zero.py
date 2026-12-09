import csv
import json
from pathlib import Path
import statistics

root = Path("ai/evidence/trace_queue_contention")
run = root / "zero_run_01"


def json_rows(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def read_json(path):
    return json.loads(path.read_text())


supervisor = json_rows(run / "supervisor.jsonl")
watchdog = json_rows(run / "watchdog.jsonl")
proc = json_rows(run / "supervisor_proc_timeline.jsonl")
summary = read_json(run / "proc_observer_summary.json")
calls = {row["sequence"]: row for row in supervisor if row.get("event") == "cmd_vel_publish_call"}
returns = {row["sequence"]: row for row in supervisor if row.get("event") == "cmd_vel_publish_return"}
pairs = []
for sequence, call in calls.items():
    returned = returns.get(sequence)
    if returned:
        pairs.append({
            "sequence": sequence,
            "start_ns": call["monotonic_ns"],
            "end_ns": returned["monotonic_ns"],
            "elapsed_ms": (returned["monotonic_ns"] - call["monotonic_ns"]) / 1e6,
            "linear_x": call.get("linear_x"),
            "angular_z": call.get("angular_z"),
        })
pairs.sort(key=lambda row: row["start_ns"])
refreshes = [row for row in watchdog if row.get("event") == "lease_refresh"]
receives = [row for row in watchdog if row.get("event") == "command_receive"]
expirations = [row for row in watchdog if row.get("event") == "watchdog_expired"]
refresh_by_sequence = {row["sequence"]: row for row in refreshes}
receive_refresh_pairs = [
    (row, refresh_by_sequence.get(row["sequence"] + 1)) for row in receives
]
receive_refresh_pairs = [(received, refreshed) for received, refreshed in receive_refresh_pairs
                         if refreshed is not None and refreshed["pid"] == received["pid"]]
watchdog_status = (run / "watchdog.log").read_text()
status_payloads = []
for line in watchdog_status.splitlines():
    marker = 'data: "'
    if marker in line:
        status_payloads.append(line.split(marker, 1)[1].split('"', 1)[0])
ops = {}
for row in proc:
    if row.get("classification") != "futex_wait":
        continue
    fields = str(row.get("syscall", "")).split()
    if len(fields) > 2 and fields[0] == "202":
        ops[fields[2]] = ops.get(fields[2], 0) + 1
longest = {}
current_key = None
current_rows = []
for row in proc:
    fields = str(row.get("syscall", "")).split()
    key = fields[2] if row.get("classification") == "futex_wait" and len(fields) > 2 and fields[0] == "202" else None
    if key != current_key or (current_rows and row["monotonic_ns"] - current_rows[-1]["monotonic_ns"] > 30_000_000):
        if current_rows:
            duration = current_rows[-1]["monotonic_ns"] - current_rows[0]["monotonic_ns"]
            best = longest.get(current_key)
            if best is None or duration > best["duration_ns"]:
                longest[current_key] = {"duration_ns": duration, "first": current_rows[0], "last": current_rows[-1]}
        current_rows = []
    if key is not None:
        current_rows.append(row)
    current_key = key
if current_rows:
    duration = current_rows[-1]["monotonic_ns"] - current_rows[0]["monotonic_ns"]
    best = longest.get(current_key)
    if best is None or duration > best["duration_ns"]:
        longest[current_key] = {"duration_ns": duration, "first": current_rows[0], "last": current_rows[-1]}

max_pair = max(pairs, key=lambda row: row["elapsed_ms"]) if pairs else None
overlaps = []
if max_pair:
    overlaps = [row for row in proc if max_pair["start_ns"] <= row["monotonic_ns"] <= max_pair["end_ns"]]
with (run / "preflight_final_commands.csv").open(newline="") as stream:
    commands = list(csv.DictReader(stream))
commands_zero = all(float(row["vx"]) == 0.0 and float(row["yaw_rate"]) == 0.0 for row in commands)
source_event = next((row for row in supervisor if row.get("event") == "runtime_source_provenance"), None)
ptrace_event = next((row for row in supervisor if row.get("event") == "diagnostic_ptracer_authorized"), None)
result = {
    "run": "zero_run_01",
    "observer_exit": int((run / "observer_exit_code.txt").read_text().split("=")[1]),
    "child_exit": summary.get("probe_exit"),
    "observer_error": summary.get("observer_error"),
    "boot_id": summary.get("boot_id"),
    "ros_distro": read_json(run / "observer_environment.json").get("ros_distro"),
    "rmw_implementation": read_json(run / "observer_environment.json").get("rmw_implementation"),
    "gazebo_version": read_json(run / "observer_environment.json").get("gazebo_version"),
    "ptracer_authorization_event": ptrace_event,
    "publish_events": {
        "calls": len(calls), "returns": len(returns), "paired": len(pairs),
        "all_zero": all(row["linear_x"] == 0.0 and row["angular_z"] == 0.0 for row in pairs),
        "max_elapsed_ms": max_pair["elapsed_ms"] if max_pair else None,
        "max_elapsed_record": max_pair,
        "calls_over_10ms": sum(row["elapsed_ms"] > 10 for row in pairs),
        "calls_over_100ms": sum(row["elapsed_ms"] > 100 for row in pairs),
    },
    "proc_observer": {
        "samples": summary.get("samples"),
        "sample_cost_ms_p50": summary.get("sample_cost_ms_p50"),
        "sample_cost_ms_p95": summary.get("sample_cost_ms_p95"),
        "native_stack_captured": summary.get("native_stack_captured"),
        "proc_read_errors": summary.get("proc_read_error_count"),
        "op_counts": ops,
        "longest_observed_futex_waits_ms": {
            key: value["duration_ns"] / 1e6 for key, value in longest.items()
        },
        "samples_during_max_publish": [
            {"monotonic_ns": row["monotonic_ns"], "classification": row.get("classification"),
             "syscall": row.get("syscall"), "pending_publish_sequence": row.get("pending_publish_sequence")}
            for row in overlaps
        ],
    },
    "watchdog": {
        "command_receives": len(receives), "lease_refreshes": len(refreshes),
        "receive_refresh_pairs_in_same_callback": len(receive_refresh_pairs),
        "max_receive_to_refresh_ms": max((refreshed["monotonic_ns"] - received["monotonic_ns"]
                                          for received, refreshed in receive_refresh_pairs), default=0) / 1e6,
        "max_inter_refresh_gap_ms": max((b["monotonic_ns"] - a["monotonic_ns"]
                                         for a, b in zip(refreshes, refreshes[1:])), default=0) / 1e6,
        "expirations": len(expirations),
        "max_age_at_command_receive_ms": max((float(row.get("command_age_ms", -1))
                                              for row in receives), default=None),
        "last_watchdog_status_payload": status_payloads[-1] if status_payloads else None,
        "all_post_stop_statuses_report_zero_wheel_targets": bool(status_payloads)
            and all("wheel_targets_zero=true" in value for value in status_payloads
                    if "emergency_stop" in value),
    },
    "arm": read_json(run / "explicit_arm.json"),
    "stop": read_json(run / "preflight_stop_event.json"),
    "final_commands": {"count": len(commands), "all_zero": commands_zero},
    "post_stop_watchdog_status_log": "watchdog.log",
    "trace_summary": read_json(run / "supervisor.jsonl.summary.json"),
    "runtime_source_provenance": source_event,
    "evidence_files": sorted(path.name for path in run.iterdir() if path.is_file()),
}
(root / "analysis_zero_run_01.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))