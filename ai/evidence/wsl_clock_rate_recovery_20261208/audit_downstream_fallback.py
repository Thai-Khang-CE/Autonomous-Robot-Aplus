"""Audit current bounded downstream-loss fixtures from raw data only."""
import ast,csv,hashlib,json,math,struct,sys
from pathlib import Path
ROOT=Path('/home/nvviet05/robot_aplus_ws/repo')
d=Path(sys.argv[1]).resolve(); read=lambda name:json.loads((d/name).read_text())
rows=lambda name:[json.loads(line) for line in (d/name).read_text().splitlines()]
res=read('fallback_result.json'); injection=read('fallback_injection.json')
assert res['result']=='PASS' and int((d/'probe_exit.txt').read_text())==0
assert res['stop_limit_s']==.85 and res['watchdog_limit_ms']==300
assert res['policy_active_window_s']<=.8 and res['fault_after_active_start_s']<=.55
assert res['fault_wall']==injection['fault_wall'] and res['fault_signal']==injection['signal']=='SIGSTOP'
config=read('run_config.json'); expected=json.loads((d.parent/'fixture_preflight_02/approved_policy_fixture.json').read_text())
assert config['fixture_fingerprint']==expected
identity=read('supervisor_identity.json');plugin=read('loaded_plugin_identity.json')
owner=read('owner_at_gate.json');pub,=owner['ros_cmd_vel']
assert pub['node']=='command_safety_supervisor' and pub['gid']==identity['gid'] and owner['supervisor_pid']==identity['pid']
bridge=read('command_bridge_identity.json')['process']
assert hashlib.sha256(Path(bridge['exe']).read_bytes()).hexdigest()==expected['parameter_bridge']
assert hashlib.sha256(Path(plugin['mapped_library_path']).read_bytes()).hexdigest()==expected['libcommand_watchdog.so']
expected_target=identity if res['fault_target']=='supervisor' else bridge
assert injection['target']['pid']==expected_target['pid'] and injection['target']['start_ticks']==expected_target['start_ticks']
assert injection['boot_id']==identity['boot']
sup=rows('supervisor.jsonl');wd=rows('watchdog.jsonl')
assert all(x['boot_id']==identity['boot'] for x in sup+wd)
assert all(x['clock']=='CLOCK_MONOTONIC' and x['epoch']==res['clock_epoch'] for x in wd)
assert [x['sequence'] for x in wd]==list(range(1,len(wd)+1))
arms=[x for x in sup if x['event']=='arm_transition'];assert len(arms)==1 and arms[0]['accepted']
expires=[x for x in wd if x['event']=='watchdog_expired'];assert len(expires)==1
expiry=expires[0]
assert res['fault_wall']<=expiry['monotonic_ns']/1e9<res['fault_wall']+res['stop_gazebo_wall_s']<res['primary_estop_trigger_wall']
assert expiry['command_age_ms']>=300
assert not any(x['event']=='simulator_stalled' for x in wd)
for key in ['supervisor','watchdog']:
 summary=read(key+'.jsonl.summary.json');assert summary['dropped']==0 and summary['boot_id']==identity['boot']
 if key=='supervisor':assert summary['completed'] and summary['written']==len(sup) and summary['error'] is None
 else:assert summary['writer_joined'] and summary['written_through_sequence']==wd[-1]['sequence']
c={x['sequence'] for x in sup if x['event']=='cmd_vel_publish_call'}
t={x['sequence'] for x in sup if x['event']=='cmd_vel_publish_return'}
assert c==t==set(range(1,max(c)+1))
bridge_file,=list(d.glob('bridge-*.bin'))
frames=[x for x in struct.iter_unpack('=5Q',bridge_file.read_bytes()) if any(x)]
assert [x[0] for x in frames]==list(range(1,len(frames)+1));codes=[x[3] for x in frames]
assert codes[:2]==[1,2] and 12 in codes
assert [x for x in codes[2:] if x not in (9,12)]==[3,4,5,6,7,8]*codes.count(3)
with (d/'gazebo_pose.csv').open() as f:truth=[(float(x['sim']),float(x['wall']),float(x['x']),float(x['y']),x['state'],x['wheel_targets_zero']=='True',float(x['yaw'])) for x in csv.DictReader(f)]
with (d/'odometry.csv').open() as f:odom=[tuple(float(x[k]) for k in ('sim','wall','x','y','vx','yaw','yaw_rate')) for x in csv.DictReader(f)]
with (d/'accepted_commands.csv').open() as f:final=list(csv.DictReader(f))
assert sum(float(x['vx'])!=0 or float(x['yaw_rate'])!=0 for x in final)==res['nonzero_final_commands']>0
assert all(0<=float(x['vx'])<=.02+1e-9 and abs(float(x['yaw_rate']))<=.04+1e-9 for x in final)
assert all(float(x['vx'])==float(x['yaw_rate'])==0 for x in final if float(x['receipt_wall'])>=res['resume_boundary_wall'])
assert all(x[4]=='emergency_stop' and x[5] for x in truth if x[1]>=res['resume_boundary_wall'])
fn=next(x for x in ast.parse((ROOT/'ai/scripts/verify_policy_navigation.py').read_text()).body if isinstance(x,ast.FunctionDef) and x.name=='verify_stopping')
ns=dict(math=math,STOP_SPEED=.003,ANGULAR_STOP_SPEED=.005,DWELL=.2,STOP_TIME=.85,STOP_DISTANCE=.04,ANGULAR_STOP_ROTATION=.03)
exec(compile(ast.Module(body=[fn],type_ignores=[]),'raw_stop_contract','exec'),ns)
metrics=ns['verify_stopping'](truth,odom,res['fault_wall'])
for key,value in metrics.items():assert abs(value-res[key])<1e-9,key
assert res['fault_wall']+max(metrics['stop_gazebo_wall_s'],metrics['stop_odom_wall_s'])<res['primary_estop_trigger_wall']
abort=rows('external_abort.jsonl');reply,=[x for x in abort if x['event']=='stop_request_return']
assert reply['success'] and reply['response_data'] and reply['clock']=='CLOCK_MONOTONIC' and reply['boot_id']==identity['boot']
assert 0<=(reply['completed_ns']-reply['deadline_ns'])/1e9<=.85
ack,=[x for x in wd if x['event']=='estop_service_return' and x['state']=='latched' and reply['requested_ns']<=x['monotonic_ns']<=reply['completed_ns']]
assert ack['monotonic_ns']/1e9<=res['resume_boundary_wall']<=res['resume_signal_sent_wall']
for path in d.glob('*.log.lifecycle.jsonl'):
 life=[json.loads(line) for line in path.read_text().splitlines()]
 assert life[-1]['event']=='cleanup_complete' and not life[-1]['members']
 assert not any(x.get('signal')=='SIGKILL' for x in life)
life=rows('launch.log.lifecycle.jsonl')
assert life[-1]['returncode']==0 and any(x['event']=='fixture_server_exited' for x in life)
output={**res,'audit':'PASS','trace_dropped':0,'bridge_frames_complete':True,'watchdog_expiration_age_ms':expiry['command_age_ms'],
 'actual_stopped_before_primary_estop':True,'native_abort_ack_before_resume':True,'same_boot':identity['boot'],
 'diagnostic_harness_sha256':hashlib.sha256((d.parent/'verify_bounded_downstream_fallback_v3.py').read_bytes()).hexdigest(),
 'historical_causes':'UNRESOLVED; unchanged historical artifacts'}
with (d/'downstream_fallback_audit.json').open('x') as f:json.dump(output,f,indent=2)
print(json.dumps(output,indent=2))
