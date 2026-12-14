"""Align streams on CLOCK_MONOTONIC within one run. Counters are process-local."""
import csv
import json
import re
import statistics
import struct
import sys
from pathlib import Path

d = Path(sys.argv[1])
read = lambda name: [json.loads(x) for x in (d / name).read_text().splitlines()]
s, g = read("supervisor.jsonl"), read("watchdog.jsonl")
clock_ids = {r["boot_id"] for r in s + g}
assert len(clock_ids) == 1
rx = [r["monotonic_ns"] for r in g if r["event"] == "command_receive"]
stop = next(r["monotonic_ns"] for r in g if r["event"] == "stop_request_received")
window = lambda t: "before_first" if t < rx[0] else "first_to_last" if t <= rx[-1] else "until_stop" if t < stop else "after_stop"
events = [(r["monotonic_ns"], stream, r["event"], r.get("sequence","")) for stream, rows in (("S",s),("G",g)) for r in rows]
counts = {}
for stream, ev in (("S","cmd_vel_publish_call"),("S","cmd_vel_publish_return"),("G","command_receive"),("G","lease_refresh")):
    counts[ev] = [sum(a==stream and b==ev and window(t)==w for t,a,b,_ in events) for w in ("before_first","first_to_last","until_stop","after_stop")]
report = {"counts":counts,"boot":clock_ids.pop(),"stop_ns":stop,"first_rx":rx[0],"last_rx":rx[-1]}
assert all(r["linear_x"]==r["angular_z"]==0 for r in s if r["event"]=="cmd_vel_publish_call")
for file in d.glob("bridge-*.bin"):
    rows=[v for v in struct.iter_unpack("=4Q", file.read_bytes()) if any(v)]
    assert rows and [v[0] for v in rows]==list(range(1,len(rows)+1))
    codes=[v[3] for v in rows]
    pid=file.stem.split("-")[1]
    log=(d/"launch.log").read_text()
    assert re.search("bridge_trace pid="+pid+r" .*boot="+report["boot"], log)
    assert codes[:2]==[1,2] and 12 in codes and codes.index(12)>1
    assert [x for x in codes[2:] if x not in (9,12)]==[3,4,5,6,7,8]*codes.count(3), codes[-20:]
    durations=[(rows[i+5][1]-v[1])/1000 for i,v in enumerate(rows) if v[3]==3]
    report["bridge"]={"callbacks":len(durations),"pid":pid,"duration_us_median":statistics.median(durations),"duration_us_max":max(durations),"callback_window_counts":[sum(v[3]==3 and window(v[1])==w for v in rows) for w in ("before_first","first_to_last","until_stop","after_stop")]}
    events.extend((t,"B",code,seq) for seq,t,tid,code in rows)
if d.name.startswith(("probe","strict")):
    assert not re.search(r"process has died|Aborted \(Signal", (d/"launch.log").read_text())
    original = json.loads((d/"owner_at_gate.json").read_text())["ros_cmd_vel"]
    assert len(original)==1 and original[0]["node"]=="command_safety_supervisor"
    calls = {x["sequence"] for x in s if x["event"]=="cmd_vel_publish_call" and x["monotonic_ns"]<stop}
    returns = {x["sequence"] for x in s if x["event"]=="cmd_vel_publish_return"}
    assert calls and calls <= returns
    report["unreturned_publish_seq"] = sorted({x["sequence"] for x in s if x["event"]=="cmd_vel_publish_call"} - returns)
    report["max_watchdog_age_ms"] = max(x["command_age_ms"] for x in g if x["event"]=="command_receive")
    report["max_gaps_ms"] = {}
    for key, rows, name in (("supervisor",s,"cmd_vel_publish_call"),("wd_receive",g,"command_receive"),("wd_refresh",g,"lease_refresh")):
        times=[x["monotonic_ns"] for x in rows if x["event"]==name and x["monotonic_ns"]<stop]
        report["max_gaps_ms"][key]=max(b-a for a,b in zip(times,times[1:]))/1e6
    for key, code in (("bridge_entry",3),("bridge_forward_return",7)):
        times=[t for t,a,b,n in events if a=="B" and b==code and t<stop]
        report["max_gaps_ms"][key]=max(b-a for a,b in zip(times,times[1:]))/1e6
    assert "bridge" in report and 'dropped=0' in (d/"launch.log").read_text()
    assert [r["sequence"] for r in g]==list(range(1,len(g)+1))
    assert not any(r["event"]=="watchdog_expired" for r in g)
out=Path(__file__).parent
with (out/(d.name+"_aligned.csv")).open("x") as f:
    w=csv.writer(f);w.writerow(("monotonic_ns","source","event","local_sequence","window"))
    for t,a,b,n in sorted(events): w.writerow((t,a,b,n,window(t)))
print(json.dumps(report,indent=2))
