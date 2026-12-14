import csv
import json
from pathlib import Path
import sys

run = Path(sys.argv[1])

def read_jsonl(name):
    return [json.loads(line) for line in (run / name).read_text().splitlines()]

def read_csv(name):
    with (run / name).open() as source:
        return list(csv.DictReader(source))

stop = json.loads((run / "preflight_stop_event.json").read_text())
supervisor = read_jsonl("supervisor.jsonl")
watchdog = read_jsonl("watchdog.jsonl")
assert "{0}".format(stop["event_id"]) in (run / "watchdog.log").read_text()
assert "wheel_targets_zero=false" not in (run / "watchdog.log").read_text()
assert not any(row["event"] == "arm_transition" for row in supervisor)
calls = [row for row in supervisor if row["event"] == "cmd_vel_publish_call"]
assert calls and all(row["linear_x"] == row["angular_z"] == 0 for row in calls)
assert {row["sequence"] for row in calls} == {
    row["sequence"] for row in supervisor if row["event"] == "cmd_vel_publish_return"
}
accepted = read_csv("preflight_final_commands.csv")
assert accepted and all(float(row["vx"]) == float(row["yaw_rate"]) == 0 for row in accepted)
candidates = read_csv("candidates.csv")
assert len(candidates) >= 8
received = [row for row in watchdog if row["event"] == "command_receive"]
assert received
assert not any(row["event"] == "watchdog_expired"
               and row["monotonic_ns"] < stop["trigger_monotonic_wall"] * 1e9
               for row in watchdog)
for name in ("launch.log.lifecycle.jsonl", "worker.log.lifecycle.jsonl", "supervisor.log.lifecycle.jsonl"):
    lifecycle = read_jsonl(name)
    assert lifecycle[-1]["event"] == "cleanup_complete" and not lifecycle[-1]["members"]
    assert not any(row.get("signal") == "SIGKILL" for row in lifecycle)
print(json.dumps({"result": "PASS", "arm": False, "all_zero_final": True,
                  "candidates": len(candidates), "accepted_observations": len(accepted),
                  "max_lease_age_ms": max(row["command_age_ms"] for row in received),
                  "stop_event": stop["event_id"]}, indent=2))
