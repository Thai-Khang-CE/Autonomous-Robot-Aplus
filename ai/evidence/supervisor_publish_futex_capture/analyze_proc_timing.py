import json, pathlib, struct, statistics
root=pathlib.Path("ai/evidence/supervisor_publish_futex_capture")
run=root/"run_01"
def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
sup=rows(run/"supervisor.jsonl")
wd=rows(run/"watchdog.jsonl")
proc=rows(run/"supervisor_proc_timeline.jsonl")
bridge_path=next(run.glob("bridge-*.bin"))
bridge=[row for row in struct.iter_unpack("=5Q",bridge_path.read_bytes()) if row[0]]
calls={r["sequence"]:r for r in sup if r.get("event")=="cmd_vel_publish_call"}
returns={r["sequence"]:r for r in sup if r.get("event")=="cmd_vel_publish_return"}
pairs=[]
for seq,call in calls.items():
    ret=returns.get(seq)
    if ret:
        pairs.append({"seq":seq,"call_ns":call["monotonic_ns"],"return_ns":ret["monotonic_ns"],
                      "wall_ms":(ret["monotonic_ns"]-call["monotonic_ns"])/1e6,
                      "thread_cpu_ms":(ret["thread_cpu_ns"]-call["thread_cpu_ns"])/1e6})
slow=max(pairs,key=lambda row:row["wall_ms"])
def futex_runs():
    out=[]; current=[]
    for row in proc:
        if row.get("classification")=="futex_wait":
            if current and row["monotonic_ns"]-current[-1]["monotonic_ns"]>30_000_000:
                out.append(current); current=[]
            current.append(row)
        elif current:
            out.append(current); current=[]
    if current: out.append(current)
    return out
runs=futex_runs()
longest=max(runs,key=lambda group:group[-1]["monotonic_ns"]-group[0]["monotonic_ns"])
t0=slow["call_ns"]; t1=slow["return_ns"]
proc_inside=[r for r in proc if t0<=r["monotonic_ns"]<=t1]
wd_inside=[r for r in wd if t0<=r.get("monotonic_ns",0)<=t1]
sup_inside=[r for r in sup if t0<=r.get("monotonic_ns",0)<=t1]
code_names={3:"ros_subscription_callback_enter",4:"before_ros_to_gz_conversion",5:"after_ros_to_gz_conversion",6:"before_gazebo_publish",7:"gazebo_publish_return_true",11:"gazebo_publish_return_false",8:"ros_subscription_callback_exit"}
br_inside=[r for r in bridge if t0<=r[1]<=t1]
callback_starts=[r[1] for r in bridge if r[3]==3]
bridge_gaps=[(b-a)/1e6 for a,b in zip(callback_starts,callback_starts[1:])]
wd_refresh=[r for r in wd if r.get("event")=="lease_refresh"]
wd_receive=[r for r in wd if r.get("event")=="command_receive"]
summary=json.loads((run/"proc_observer_summary.json").read_text())
result={
 "clock":{"domain":"CLOCK_MONOTONIC","boot_id":sup[0]["boot_id"],"all_supervisor_watchdog_boot_ids_match":len({r["boot_id"] for r in sup+wd})==1},
 "slowest_supervisor_publish":{**slow,"call_s":slow["call_ns"]/1e9,"return_s":slow["return_ns"]/1e9,
    "correlated_trace_events":[{"event":r.get("event"),"sequence":r.get("sequence"),"mono_ns":r["monotonic_ns"],"tid":r.get("tid")} for r in sup_inside]},
 "proc_overlap":{"sample_count":len(proc_inside),
    "classification_counts":{k:sum(r.get("classification")==k for r in proc_inside) for k in sorted({r.get("classification") for r in proc_inside})},
    "longest_futex_interval_ns":[longest[0]["monotonic_ns"],longest[-1]["monotonic_ns"]],
    "longest_futex_interval_s":[longest[0]["monotonic_ns"]/1e9,longest[-1]["monotonic_ns"]/1e9],
    "longest_futex_wait_observed_ms":longest[-1].get("futex_wait_observed_ms"),
    "longest_futex_syscall":longest[-1].get("syscall"),
    "longest_futex_schedstat_first":longest[0].get("schedstat"),
    "longest_futex_schedstat_last":longest[-1].get("schedstat"),
    "longest_futex_start_ticks":longest[0].get("start_ticks"),
    "longest_futex_tids":sorted({r["tid"] for r in longest}),
    "publish_samples_in_interval":[{"mono_ns":r["monotonic_ns"],"classification":r["classification"],"wchan":r["wchan"],"syscall":r["syscall"],"pending_ms":r["pending_publish_ms"],"timer_ms":r["active_timer_ms"],"schedstat":r["schedstat"]} for r in proc_inside]},
 "bridge_during_slowest_publish":{"raw_records":len(br_inside),"events":[{"seq":r[0],"mono_ns":r[1],"tid":r[2],"event":code_names.get(r[3],f"code_{r[3]}"),"thread_cpu_ns":r[4]} for r in br_inside],
    "callback_entries_total":len(callback_starts),"callback_entry_gap_max_ms":max(bridge_gaps,default=0),
    "callback_entries_in_publish_window":sum(t0<=n<=t1 for n in callback_starts)},
 "watchdog_during_slowest_publish":{"events":[{"event":r.get("event"),"seq":r.get("sequence"),"mono_ns":r.get("monotonic_ns"),"command_age_ms":r.get("command_age_ms"),"state":r.get("state")} for r in wd_inside],
    "max_receive_command_age_ms":max((r["command_age_ms"] for r in wd_receive),default=None),
    "max_receive_gap_ms":max(((b["monotonic_ns"]-a["monotonic_ns"])/1e6 for a,b in zip(wd_receive,wd_receive[1:])),default=None),
    "max_lease_refresh_gap_ms":max(((b["monotonic_ns"]-a["monotonic_ns"])/1e6 for a,b in zip(wd_refresh,wd_refresh[1:])),default=None),
    "expiration_events":sum(r.get("event")=="watchdog_expired" for r in wd)},
 "observer":{"error":summary.get("observer_error"),"samples":summary.get("samples"),"sample_p50_ms":summary.get("sample_cost_ms_p50"),"sample_p95_ms":summary.get("sample_cost_ms_p95"),"last_sample_ns":proc[-1]["monotonic_ns"],"supervisor_shutdown_events":[r for r in sup if r.get("event")=="supervisor_shutdown"],"triggered":summary.get("futex_or_publish_stall_triggered")},
}
(root/"timing_correlation_run_01.json").write_text(json.dumps(result,indent=2)+"\n")
print(json.dumps(result,indent=2))
