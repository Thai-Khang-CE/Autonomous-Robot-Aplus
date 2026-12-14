import json, pathlib, csv,struct
d=pathlib.Path('ai/evidence/owner_gate_integration/strict')
identity=json.loads((d/'supervisor_identity.json').read_text())
owner=json.loads((d/'owner_at_gate.json').read_text())
arm=json.loads((d/'explicit_arm.json').read_text())
rows=json.loads((d/'endpoint_samples.json').read_text())
def valid(r):
 e=r['ros_cmd_vel']
 return r['supervisor_pid']==identity['pid'] and r['supervisor_exit'] is None and len(e)==1 and e[0]['gid']==identity['gid'] and e[0]['node']=='command_safety_supervisor' and e[0]['namespace']=='/' and e[0]['type']=='geometry_msgs/msg/Twist'
samples=[r for r in rows if r['wall_monotonic']<=owner['wall_monotonic']]
# Consecutive authorized samples through gate.
start=None
for r in samples:
 if valid(r):
  if start is None:start=r['wall_monotonic']
 else:start=None
assert start is not None and valid(owner)
stable=owner['wall_monotonic']-start
assert stable>=.1
assert arm['accepted']
s=[json.loads(x) for x in (d/'supervisor.jsonl').read_text().splitlines()]
g=[json.loads(x) for x in (d/'watchdog.jsonl').read_text().splitlines()]
assert len({r['boot_id'] for r in s+g})==1
assert identity['boot']==g[0]['boot_id']
assert all(r['pid']==identity['pid'] for r in s)
seq=[r['sequence'] for r in g];assert seq==list(range(1,len(seq)+1))
codes=[r[3] for r in struct.iter_unpack('=5Q',next(d.glob('bridge-*.bin')).read_bytes()) if r[0]]
assert codes[:2]==[1,2] and 12 in codes
assert [v for v in codes[2:] if v not in (9,12)]==[3,4,5,6,7,8]*codes.count(3)
with (d/'preflight_final_commands.csv').open() as f:
 final=list(csv.DictReader(f))
 assert final and all(float(r['vx'])==float(r['yaw_rate'])==0 for r in final)
assert 'wheel_targets_zero=false' not in (d/'watchdog.log').read_text()
assert not any(r['event']=='watchdog_expired' for r in g)
summary=dict(stable_owner_ms=stable*1000,pid=identity['pid'],start_ticks=identity['start_ticks'],gid=identity['gid'],boot=identity['boot'],explicit_arm=arm,supervisor_publish_calls=sum(r['event']=='cmd_vel_publish_call' for r in s),bridge_callbacks=codes.count(3),watchdog_receives=sum(r['event']=='command_receive' for r in g),lease_refreshes=sum(r['event']=='lease_refresh' for r in g),final_csv_rows=len(final),final_nonzero=0,watchdog_nonzero_targets=0,expiry=0)
print(json.dumps(summary,indent=2))
