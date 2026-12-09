import collections, csv, json, sys
from pathlib import Path

directory = Path(sys.argv[1])

def rows(name):
    with (directory / name).open() as stream:
        return [json.loads(line) for line in stream]

def maximum_interval(rows, key):
    times = [row[key] for row in rows]
    return max((b-a for a,b in zip(times,times[1:])), default=0)/1e6

p = rows("supervisor.jsonl")
w = rows("watchdog.jsonl")
native = {r["sequence"]: r for r in p if r["event"] == "native_wait_publish"}
publishes = {r["sequence"]: r for r in p if r["event"] == "cmd_vel_publish_return"}
calls = {r["sequence"]: r for r in p if r["event"] == "cmd_vel_publish_call"}
waits = [{"sequence": k, **wait} for k,row in native.items() for wait in row["slow_waits"]]
with (directory/"preflight_final_commands.csv").open() as csv_stream:
    seen = list(csv.DictReader(csv_stream))
identity = json.loads((directory/"supervisor_identity.json").read_text())
window = directory/"disarmed_observation.json"
stop = directory/"preflight_stop_event.json"
payload = {
    "supervisor_pid": identity["pid"],
    "same_boot": {r["boot_id"] for r in p+w} == {identity["boot"]},
    "all_native_records_from_supervisor_pid": all(r["pid"]==identity["pid"] for r in native.values()),
    "arm_transitions": sum(r["event"]=="arm_transition" for r in p),
    "publish_call_count": len(calls), "publish_return_count": len(publishes),
    "native_scope_count": len(native),
    "all_publish_scopes_align": bool(calls) and calls.keys()==publishes.keys()==native.keys()
        and all(publishes[k]["publish_started_ns"] <= r["start_ns"] <= r["end_ns"]
                <= publishes[k]["publish_finished_ns"] for k,r in native.items()),
    "final_observations_csv_count": len(seen),
    "all_commands_zero": all(r["linear_x"]==r["angular_z"]==0 for r in publishes.values())
        and all(float(r["vx"])==float(r["yaw_rate"])==0 for r in seen),
    "scopes_with_interposed_lock_call": sum(r["locks_observed"]>0 for r in native.values()),
    "lock_calls": sum(r["locks_observed"] for r in native.values()),
    "dropped_lock_samples": sum(r["dropped"] for r in native.values()),
    "locks_at_least_2ms": len(waits), "longest_locks": sorted(waits,key=lambda r:-r["elapsed_ns"])[:12],
    "max_publish_ms": max((r["publish_finished_ns"]-r["publish_started_ns"] for r in publishes.values()),default=0)/1e6,
    "watchdog_events": collections.Counter(r["event"] for r in w),
    "max_lease_refresh_gap_ms": maximum_interval([r for r in w if r["event"]=="lease_refresh"],"monotonic_ns"),
    "max_age_on_receive_ms": max((r["command_age_ms"] for r in w if r["event"]=="command_receive"), default=0),
    "observer_exit": (directory/"observer_exit_code.txt").read_text().strip(),
    "supervisor_trace_summary": json.loads((directory/"supervisor.jsonl.summary.json").read_text()),
    "window": json.loads(window.read_text()) if window.exists() else None,
    "stop": json.loads(stop.read_text()) if stop.exists() else None,
}
print(json.dumps(payload,indent=2))
