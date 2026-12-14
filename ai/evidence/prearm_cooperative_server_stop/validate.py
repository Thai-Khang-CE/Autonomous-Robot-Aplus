import csv,json,pathlib,re,struct,sys
d=pathlib.Path(sys.argv[1])
load=lambda n:json.loads((d/n).read_text())
rows=lambda n:[json.loads(x) for x in (d/n).read_text().splitlines()]
s,g=rows('supervisor.jsonl'),rows('watchdog.jsonl')
identity=load('supervisor_identity.json')
owner=load('owner_at_gate.json')
arm,=[r for r in s if r['event']=='arm_transition']
assert arm['accepted'] and load('explicit_arm.json')['accepted']
stop=load('preflight_stop_event.json')
observation=load('zero_observation.json')
assert observation['end_wall']-observation['start_wall']>=1.0
assert arm['monotonic_ns']/1e9<=observation['start_wall']<observation['end_wall']<=stop['trigger_monotonic_wall']
assert 0<=arm['monotonic_ns']/1e9-arm['status_wall']<=.3
assert arm['status_wall']>=arm['epoch_started_at']
assert arm['epoch']==load('explicit_arm.json')['epoch']==load('clock_before_stop.json')['epoch']
assert all(r['pid']==identity['pid'] and r['boot_id']==identity['boot'] for r in s)
assert {r['boot_id'] for r in g}=={identity['boot']}
def valid(snapshot):
 endpoints=snapshot['ros_cmd_vel']
 return snapshot['supervisor_pid']==identity['pid'] and snapshot['supervisor_exit'] is None and len(endpoints)==1 and all((
 endpoints[0]['gid']==identity['gid'],endpoints[0]['node']=='command_safety_supervisor',
 endpoints[0]['namespace']=='/',endpoints[0]['type']=='geometry_msgs/msg/Twist'))
assert valid(owner)
start=None
for r in load('endpoint_samples.json'):
 if r['wall_monotonic']>owner['wall_monotonic']:continue
 if valid(r):
  if start is None:start=r['wall_monotonic']
 else:start=None
assert start is not None and owner['wall_monotonic']-start>=.1
calls={r['sequence']:r for r in s if r['event']=='cmd_vel_publish_call'}
returns={r['sequence']:r for r in s if r['event']=='cmd_vel_publish_return'}
assert calls.keys()==returns.keys()
assert set(calls)==set(range(1,max(calls)+1))
assert all(r['linear_x']==r['angular_z']==0 for r in calls.values())
final=list(csv.DictReader((d/'preflight_final_commands.csv').open()))
assert final and all(float(r['vx'])==float(r['yaw_rate'])==0 for r in final)
assert not any(r['event']=='watchdog_expired' for r in g if r['monotonic_ns']/1e9<stop['trigger_monotonic_wall'])
assert [r['sequence'] for r in g]==list(range(1,len(g)+1))
healthy=[r for r in s if r['event']=='timer_end' and observation['start_wall']<=r['monotonic_ns']/1e9<=observation['end_wall']]
assert len(healthy)>=10
# The existing supervisor requires a scan/odom received strictly after arm.
# Its fail-closed warm-up can report stale_feedback until the first fresh pair.
assert all(r['epoch']==arm['epoch'] for r in healthy)
first_ready = next((r for r in healthy if r['reason']=='missing_command'), None)
assert first_ready is not None
assert first_ready['monotonic_ns']/1e9 - arm['monotonic_ns']/1e9 <= 0.3
assert all(
    r['reason'] == ('stale_feedback' if r['monotonic_ns'] < first_ready['monotonic_ns'] else 'missing_command')
    for r in healthy
)
assert any(r['event']=='timer_end' and r['monotonic_ns']/1e9>stop['downstream_received_wall'] and r['reason']=='downstream_stop' for r in s)
truth=(d/'watchdog.log').read_text()
assert 'wheel_targets_zero=false' not in truth
assert str(stop['event_id']) in truth
assert stop['trigger_monotonic_wall']<=stop['downstream_received_wall']<=stop['acknowledged_monotonic_wall']
for e in re.finditer(r'(expired|simulator_stalled|invalid_command|paused|qualification_boundary) wheel_targets_zero=.*? wall=([\d.]+)',truth):
 assert float(e[2])>=stop['downstream_received_wall'],'unexpected pre-stop latch'
bridge,=list(d.glob('bridge-*.bin'))
b=[r for r in struct.iter_unpack('=5Q',bridge.read_bytes()) if any(r)]
assert [r[0] for r in b]==list(range(1,len(b)+1))
codes=[r[3] for r in b]
assert codes[:2]==[1,2] and 12 in codes
assert [v for v in codes[2:] if v not in (9,12)]==[3,4,5,6,7,8]*codes.count(3) and codes.count(3)>0
log=(d/'launch.log').read_text()
assert identity['boot'] in log and 'dropped=0' in log
assert 'process has died' not in log and 'failed to terminate' not in log
python_summary=load("supervisor.jsonl.summary.json")
watchdog_summary=load("watchdog.jsonl.summary.json")
assert python_summary["completed"] and python_summary["error"] is None and python_summary["dropped"]==0
assert python_summary["written"]==len(s) and python_summary["pid"]==identity["pid"]
assert python_summary["boot_id"]==identity["boot"]
assert watchdog_summary["writer_joined"] and watchdog_summary["dropped"]==0
assert watchdog_summary["written_through_sequence"]==g[-1]["sequence"]
assert watchdog_summary["pid"]==g[0]["pid"] and watchdog_summary["boot_id"]==identity["boot"]
journal=rows("launch.log.lifecycle.jsonl")
assert journal[0]["event"]=="started" and journal[-1]["event"]=="cleanup_complete"
assert journal[-1]["returncode"]==0 and journal[-1]["members"]==[]
assert not any(r["event"]=="shutdown_owner_unverified" for r in journal)
begin, = [r for r in journal if r["event"]=="fixture_server_stop_requested"]
done, = [r for r in journal if r["event"]=="fixture_server_exited"]
assert begin["monotonic_ns"] < done["monotonic_ns"]
assert journal[-1]["monotonic_ns"]-begin["monotonic_ns"] <= 7_000_000_000
normal_signals=[r for r in journal if r["event"]=="signal_sent"]
assert len(normal_signals)==1 and normal_signals[0]["signal"]=="SIGINT" and normal_signals[0]["scope"]=="launch_owner"
assert normal_signals[0]["target_pid"] != journal[0]["pid"]
assert any(r["event"]=="wait_returned" and r["returncode"]==0 for r in journal)
assert not any(r["event"]=="wait_timeout" or r.get("signal")=="SIGKILL" for r in journal)
assert re.search(r"\[gz-1\]: process has finished cleanly",log)
for receipt in d.glob("*.log.lifecycle.jsonl"):
    events=[json.loads(x) for x in receipt.read_text().splitlines()]
    assert events[-1]["event"]=="cleanup_complete" and not events[-1]["members"]
    assert not any(r.get("signal")=="SIGKILL" for r in events), "forced teardown"

for kind in ('watchdog_input','guarded_controller'):
 for phase in ('before','after'):
  content=(d/f'gazebo_{kind}_{phase}_stop.txt').read_text().split('Subscribers',1)[0]
  assert content.count('tcp://')==1
result=dict(run=d.name,result='PASS',owner_gid=identity['gid'],pid=identity['pid'],boot=identity['boot'],start_ticks=identity['start_ticks'],
 metadata_stable_ms=(owner['wall_monotonic']-start)*1000,status_age_ms=(arm['monotonic_ns']/1e9-arm['status_wall'])*1000,
 max_lease_age_ms=max(r['command_age_ms'] for r in g if r['event']=='command_receive'),
 epoch=arm['epoch'],arm=True,stop=True,zero=True,observation_s=observation['end_wall']-observation['start_wall'],
 bridge_callbacks=codes.count(3),watchdog_receives=sum(r['event']=='command_receive' for r in g))
print(json.dumps(result,indent=2))
