import json, pathlib, statistics, math
root=pathlib.Path("ai/evidence/supervisor_publish_futex_capture")
run=root/"run_01"
def load_json(path):
    return json.loads(path.read_text())
def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
sup=rows(run/"supervisor.jsonl")
wd=rows(run/"watchdog.jsonl")
proc=rows(run/"supervisor_proc_timeline.jsonl")
summary=load_json(run/"proc_observer_summary.json")
arm=load_json(run/"explicit_arm.json")
stop=load_json(run/"preflight_stop_event.json")
calls={r.get("sequence"):r for r in sup if r.get("event")=="cmd_vel_publish_call"}
returns={r.get("sequence"):r for r in sup if r.get("event")=="cmd_vel_publish_return"}
pairs=[]
for seq,call in calls.items():
    ret=returns.get(seq)
    if ret:
        pairs.append((seq, (ret["monotonic_ns"]-call["monotonic_ns"])/1e6,
                      call.get("linear_x"),call.get("angular_z")))
exp=[r for r in wd if r.get("event")=="watchdog_expired"]
refresh=[r for r in wd if r.get("event")=="lease_refresh"]
maxgap=max(((b["monotonic_ns"]-a["monotonic_ns"])/1e6 for a,b in zip(refresh,refresh[1:])), default=0)
ages=[float(r.get("command_age_ms",0)) for r in refresh]
max_publish=max((v[1] for v in pairs),default=None)
futex_runs=[]
current=[]
for row in proc:
    if row.get("classification")=="futex_wait":
        if current and row["monotonic_ns"]-current[-1]["monotonic_ns"] > 30_000_000:
            futex_runs.append(current); current=[]
        current.append(row)
    elif current:
        futex_runs.append(current); current=[]
if current: futex_runs.append(current)
longest=max(futex_runs,key=lambda run: run[-1]["monotonic_ns"]-run[0]["monotonic_ns"],default=[])
host_path=root/"host_resources_attempt_03.jsonl"
host=rows(host_path) if host_path.exists() else []
host_cpu=[r["host_cpu_percent"] for r in host if isinstance(r.get("host_cpu_percent"),(int,float))]
host_mem=[r["available_memory_mb"] for r in host if isinstance(r.get("available_memory_mb"),(int,float))]
vmmem=[r["vmmemwsl_working_set_bytes"] for r in host if isinstance(r.get("vmmemwsl_working_set_bytes"),(int,float))]
result={
 "probe": {"child_exit": summary.get("probe_exit"),"observer_error":summary.get("observer_error"),
           "wall_s":summary.get("observer_wall_s"),"samples":summary.get("samples"),
           "sample_cost_ms_p50":summary.get("sample_cost_ms_p50"),
           "sample_cost_ms_p95":summary.get("sample_cost_ms_p95"),
           "triggered":summary.get("futex_or_publish_stall_triggered")},
 "arm":arm,"stop":stop,
 "supervisor": {"trace_events":len(sup),"calls":len(calls),"returns":len(returns),
                "paired":len(pairs),"max_publish_ms":max_publish,
                "max_publish_record":max(pairs,key=lambda v:v[1]) if pairs else None,
                "all_paired_commands_zero":all(v[2]==0 and v[3]==0 for v in pairs),
                "events":dict((name,sum(r.get("event")==name for r in sup)) for name in sorted({r.get("event") for r in sup}))},
 "watchdog":{"events":dict((name,sum(r.get("event")==name for r in wd)) for name in sorted({r.get("event") for r in wd})),
             "refreshes":len(refresh),"max_refresh_gap_ms":maxgap,
             "max_command_age_ms":max(ages,default=None),"expired":len(exp),
             "last_events":[{k:r.get(k) for k in ("event","sequence","monotonic_ns","command_age_ms","state","sim_ns")} for r in wd[-5:]]},
 "proc":{"rows":len(proc),"class_counts":dict((name,sum(r.get("classification")==name for r in proc)) for name in sorted({r.get("classification") for r in proc})),
         "max_contiguous_futex_wait_ms":((longest[-1]["monotonic_ns"]-longest[0]["monotonic_ns"])/1e6 if longest else 0),
         "longest_futex_first":longest[0] if longest else None,
         "longest_futex_last":longest[-1] if longest else None,
         "max_pending_publish_ms":max((r.get("pending_publish_ms",0) for r in proc),default=0),
         "max_active_timer_ms":max((r.get("active_timer_ms",0) for r in proc),default=0)},
 "host":{"sample_count":len(host),"cpu_percent_min":min(host_cpu,default=None),"cpu_percent_max":max(host_cpu,default=None),
         "cpu_percent_median":statistics.median(host_cpu) if host_cpu else None,
         "available_memory_mb_min":min(host_mem,default=None),"available_memory_mb_max":max(host_mem,default=None),
         "vmmem_working_set_bytes_min":min(vmmem,default=None),"vmmem_working_set_bytes_max":max(vmmem,default=None),
         "sample_errors":[r.get("error") for r in host if r.get("error")]},
 "files": sorted(p.name for p in run.iterdir() if p.is_file())
}
(root/"analysis_run_01.json").write_text(json.dumps(result,indent=2)+"\n")
print(json.dumps(result,indent=2))
