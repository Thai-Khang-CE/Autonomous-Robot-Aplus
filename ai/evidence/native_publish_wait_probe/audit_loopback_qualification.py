import csv
import json
from pathlib import Path

base = Path(__file__).resolve().parent
batch = base / "loopback_qualification_02"
outcomes = [json.loads(line) for line in (batch / "outcomes.jsonl").read_text().splitlines()]
results = []
for outcome in outcomes:
    if outcome["result"] != "PASS":
        results.append(outcome)
        continue
    run = batch / f"run_{outcome['run']:02d}"
    result = json.loads((run/"validator.log").read_text())
    transport = json.loads((run/"supervisor_transport.json").read_text())
    p = [json.loads(line) for line in (run/"supervisor.jsonl").read_text().splitlines()]
    publishes = [r for r in p if r["event"] == "cmd_vel_publish_return"]
    g = [json.loads(line) for line in (run/"watchdog.jsonl").read_text().splitlines()]
    with (run/"preflight_final_commands.csv").open() as stream:
        final = list(csv.DictReader(stream))
    s = json.loads((run/"preflight_stop_event.json").read_text())
    shutdown = [json.loads(line) for line in (run/"launch.log.lifecycle.jsonl").read_text().splitlines()]
    assert transport["process_profile_matches"] and not transport["dds_shm_mappings"]
    assert result["arm"] and result["stop"] and result["zero"]
    assert all(float(r["vx"]) == float(r["yaw_rate"]) == 0 for r in final)
    assert all(r["linear_x"] == r["angular_z"] == 0 for r in publishes)
    assert not any(r["event"] == "watchdog_expired" for r in g)
    assert result["max_lease_age_ms"] <= 300
    assert all(outcome[key] == 0 for key in ("probe_exit","validator_exit"))
    assert outcome["shutdown_on_update_thread"]
    finish, = [r for r in shutdown if r["event"]=="fixture_server_exited"]
    started, = [r for r in shutdown if r["event"]=="fixture_server_stop_requested"]
    results.append({
        **result,
        "pub_count": len(publishes),
        "observed_final_count": len(final),
        "max_publish_ms": max(r["publish_finished_ns"]-r["publish_started_ns"] for r in publishes)/1e6,
        "request_to_stop_ack_ms": (s["acknowledged_monotonic_wall"]-s["trigger_monotonic_wall"])*1000,
        "cooperative_exit_ms": (finish["monotonic_ns"]-started["monotonic_ns"])/1e6,
        "profile_sha256": transport["profile_sha256"],
    })
passes = [r for r in results if r["result"]=="PASS"]
report = {
    "pass": len(passes), "fail": len(results)-len(passes), "not_run": 10-len(results),
    "summary": {
        "published_zeros": sum(r["pub_count"] for r in passes),
        "observed_ros_zeros": sum(r["observed_final_count"] for r in passes),
        "max_lease_age_ms": max((r["max_lease_age_ms"] for r in passes),default=None),
        "max_publish_ms": max((r["max_publish_ms"] for r in passes),default=None),
        "max_cooperative_exit_ms": max((r["cooperative_exit_ms"] for r in passes),default=None),
    },
    "results": results,
}
with (batch/"qualification_summary.json").open("x") as stream:
    json.dump(report,stream,indent=2)
print(json.dumps({key: value for key,value in report.items() if key!="results"},indent=2))
