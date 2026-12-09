import json, sys, csv, struct
from pathlib import Path
d=Path(sys.argv[1])
load=lambda name: json.loads((d/name).read_text())
rows=lambda name: [json.loads(x) for x in (d/name).read_text().splitlines()]
s,g=rows('supervisor.jsonl'),rows('watchdog.jsonl')
arm,=[r for r in s if r['event']=='arm_transition']
assert arm['accepted'] and load('explicit_arm.json')['accepted']
source=arm['status_wall']
assert source>=arm['epoch_started_at'] and arm['epoch']==load('explicit_arm.json')['epoch']
assert arm['downstream']=='zero_only'
status=(d/'watchdog.log').read_text()
assert 'wall='+format(source,'.6f') in status
cmds=[r for r in s if r['event']=='cmd_vel_publish_call']
assert cmds and all(r['linear_x']==r['angular_z']==0 for r in cmds)
assert all(float(r['vx'])==float(r['yaw_rate'])==0 for r in csv.DictReader((d/'preflight_final_commands.csv').open()))
assert len(set(r['boot_id'] for r in s+g))==1
boot=g[0]['boot_id']
bridge=[r for r in struct.iter_unpack('=5Q',next(d.glob('bridge-*.bin')).read_bytes()) if any(r)]
codes=[r[3] for r in bridge]
assert [r[0] for r in bridge]==list(range(1,len(bridge)+1))
assert codes[:2]==[1,2] and 12 in codes
assert [v for v in codes[2:] if v not in (9,12)]==[3,4,5,6,7,8]*codes.count(3) and 3 in codes
log=(d/'launch.log').read_text()
assert boot in log and 'dropped=0' in log and 'process has died' not in log
assert [r['sequence'] for r in g]==list(range(1,len(g)+1))
stop=next(r['monotonic_ns'] for r in g if r['event']=='stop_request_received')
assert not any(r['event']=='watchdog_expired' and r['monotonic_ns']<stop for r in g)
assert len(load('owner_at_gate.json')['ros_cmd_vel'])==1
first=lambda ev: next(r['monotonic_ns'] for r in g if r['event']==ev)
print(json.dumps(dict(arm_status_wall=source,arm_trace_wall=arm['monotonic_ns']/1e9,stop_ns=stop,epoch=arm['epoch'],bridge_subscription_created=bridge[1][1],first_bridge_callback=bridge[2][1],first_receive=first('command_receive'),first_refresh=first('lease_refresh'),publishes=len(cmds),max_age_ms=max(r['command_age_ms'] for r in g if r['event']=='command_receive')),indent=2))
