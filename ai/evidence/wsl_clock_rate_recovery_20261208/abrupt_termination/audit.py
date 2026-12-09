"""Independent raw-data audit for intentional bounded process death, not nominal trace completeness."""
import ast,csv,hashlib,json,math,struct,sys
from pathlib import Path
ROOT=Path('/home/nvviet05/robot_aplus_ws/repo')
d=Path(sys.argv[1]).resolve(); read=lambda name:json.loads((d/name).read_text())
def rows(name):
 raw=(d/name).read_text()
 complete=raw if raw.endswith('\n') else raw.rsplit('\n',1)[0] if '\n' in raw else ''
 return [json.loads(x) for x in complete.splitlines()]
res=read('fallback_result.json'); injection=read('fallback_injection.json'); death=read('process_death.json')
assert res['result']=='PASS' and int((d/'probe_exit.txt').read_text())==0
assert res['fault_signal']==injection['signal']=='SIGKILL'
assert res['stop_limit_s']==.85 and res['watchdog_limit_ms']==300
assert res['policy_active_window_s']<=.8 and res['fault_after_active_start_s']<=.55
assert res['fault_wall']==injection['fault_wall']<=injection['signal_sent_wall']
assert death['pidfd_exit_readable'] and death['observed_wall']==res['process_death_observed_wall']
assert injection['signal_sent_wall']<=death['observed_wall']<res['expired_first_status_wall']
assert death['remaining_identity'] is None or death['remaining_identity']['state']=='Z'
assert res['no_restart_or_resume'] and res['no_automatic_rearm']
identity=read('supervisor_identity.json');plugin=read('loaded_plugin_identity.json');bridge=read('command_bridge_identity.json')['process']
assert identity['boot']==death['boot_id']==injection['boot_id']
expected_target=identity if res['fault_target']=='supervisor' else bridge
assert injection['target']['pid']==expected_target['pid'] and injection['target']['start_ticks']==expected_target['start_ticks']
owner=read('owner_at_gate.json');publisher,=owner['ros_cmd_vel']
assert publisher['node']=='command_safety_supervisor' and publisher['gid']==identity['gid'] and owner['supervisor_pid']==identity['pid']
config=read('run_config.json');expected=json.loads((d.parent.parent/'fixture_preflight_02/approved_policy_fixture.json').read_text())
assert config['fixture_fingerprint']==expected
assert hashlib.sha256(Path(bridge['exe']).read_bytes()).hexdigest()==expected['parameter_bridge']
assert hashlib.sha256(Path(plugin['mapped_library_path']).read_bytes()).hexdigest()==expected['libcommand_watchdog.so']
wd=rows('watchdog.jsonl');sup=rows('supervisor.jsonl')
assert wd and sup and all(x['boot_id']==identity['boot'] for x in sup+wd)
assert all(x['clock']=='CLOCK_MONOTONIC' and x['epoch']==res['clock_epoch'] for x in wd)
assert [x['sequence'] for x in wd]==list(range(1,len(wd)+1))
assert sum(x['event']=='armed' for x in wd)==1
assert sum(x['event']=='arm_transition' for x in sup)==1 and all(x['accepted'] for x in sup if x['event']=='arm_transition')
expires=[x for x in wd if x['event']=='watchdog_expired'];assert len(expires)==1
expiry=expires[0]
assert death['observed_wall']<=expiry['monotonic_ns']/1e9<=res['fault_wall']+res['stop_gazebo_wall_s']<res['primary_estop_trigger_wall']
assert expiry['command_age_ms']>=300 and not any(x['event']=='simulator_stalled' for x in wd)
summary=read('watchdog.jsonl.summary.json')
assert summary['writer_joined'] and summary['dropped']==0 and summary['written_through_sequence']==wd[-1]['sequence']
assert summary['pid']==plugin['process_identity']['pid'] and summary['boot_id']==identity['boot']
sup_summary_path=d/'supervisor.jsonl.summary.json'
trace_limit={}
if res['fault_target']=='supervisor':
 assert not sup_summary_path.exists(), 'unexpected graceful summary for SIGKILL fixture'
 life=rows('supervisor.log.lifecycle.jsonl');assert life[-1]['returncode']==-9 and not life[-1]['members']
 trace_limit['supervisor']='intentional SIGKILL: valid persisted prefix; queued tail and terminal summary UNOBSERVED'
else:
 ss=read('supervisor.jsonl.summary.json')
 assert ss['completed'] and ss['dropped']==0 and ss['written']==len(sup) and ss['error'] is None
 assert res['target_pid']!=identity['pid']
 trace_limit['supervisor']='complete'
bridge_file,=list(d.glob('bridge-*.bin'))
frames=[x for x in struct.iter_unpack('=5Q',bridge_file.read_bytes()) if any(x)]
assert [x[0] for x in frames]==list(range(1,len(frames)+1));codes=[x[3] for x in frames]
assert codes[:2]==[1,2]
callback=[x for x in codes[2:] if x not in (9,12)]
pattern=[3,4,5,6,7,8]
assert callback==[pattern[i%6] for i in range(len(callback))]
if res['fault_target']=='bridge':
 assert 12 not in codes
 trace_limit['bridge']='intentional SIGKILL: mmap prefix captured; partial last callback/terminal shutdown UNOBSERVED'
else:
 assert 12 in codes and len(callback)%6==0
 trace_limit['bridge']='complete'
with (d/'gazebo_pose.csv').open() as f:truth=[(float(x['sim']),float(x['wall']),float(x['x']),float(x['y']),x['state'],x['wheel_targets_zero']=='True',float(x['yaw'])) for x in csv.DictReader(f)]
with (d/'odometry.csv').open() as f:odom=[tuple(float(x[k]) for k in ('sim','wall','x','y','vx','yaw','yaw_rate')) for x in csv.DictReader(f)]
with (d/'accepted_commands.csv').open() as f:final=list(csv.DictReader(f))
assert final and sum(float(x['vx'])!=0 or float(x['yaw_rate'])!=0 for x in final)==res['nonzero_final_commands']>0
assert all(0<=float(x['vx'])<=.02+1e-9 and abs(float(x['yaw_rate']))<=.04+1e-9 for x in final)
fn=next(x for x in ast.parse((ROOT/'ai/scripts/verify_policy_navigation.py').read_text()).body if isinstance(x,ast.FunctionDef) and x.name=='verify_stopping')
ns=dict(math=math,STOP_SPEED=.003,ANGULAR_STOP_SPEED=.005,DWELL=.2,STOP_TIME=.85,STOP_DISTANCE=.04,ANGULAR_STOP_ROTATION=.03)
exec(compile(ast.Module(body=[fn],type_ignores=[]),'raw_stop_contract','exec'),ns)
metrics=ns['verify_stopping'](truth,odom,res['fault_wall'])
for key,value in metrics.items():assert abs(value-res[key])<1e-9,key
assert res['fault_wall']+max(metrics['stop_gazebo_wall_s'],metrics['stop_odom_wall_s'])<res['primary_estop_trigger_wall']
abort=rows('external_abort.jsonl');reply,=[x for x in abort if x['event']=='stop_request_return']
assert reply['success'] and reply['response_data'] and reply['boot_id']==identity['boot']
assert 0<=(reply['completed_ns']-reply['deadline_ns'])/1e9<=.85
ack,=[x for x in wd if x['event']=='estop_service_return' and x['state']=='latched' and reply['requested_ns']<=x['monotonic_ns']<=reply['completed_ns']]
assert all(x[5] and x[4]=='emergency_stop' for x in truth if x[1]>=ack['monotonic_ns']/1e9)
assert all(float(x['vx'])==float(x['yaw_rate'])==0 for x in final if float(x['receipt_wall'])>=reply['completed_ns']/1e9)
for path in d.glob('*.log.lifecycle.jsonl'):
 life=[json.loads(line) for line in path.read_text().splitlines()]
 assert life[-1]['event']=='cleanup_complete' and not life[-1]['members']
 assert not any(x.get('signal')=='SIGKILL' for x in life), 'unexpected forced cleanup kill'
life=rows('launch.log.lifecycle.jsonl')
assert life[-1]['returncode']==0 and any(x['event']=='fixture_server_exited' for x in life)
launch=(d/'launch.log').read_text()
assert 'process has finished cleanly [pid '+str(plugin['process_identity']['pid'])+']' in launch
if res['fault_target']=='bridge':
 assert 'process has died [pid '+str(bridge['pid'])+', exit code -9' in launch
else:assert 'process has died' not in launch
endpoints=read('endpoints_after_death.json')
assert len(endpoints['ros_cmd_vel'])<=1 and all(x['gid']==identity['gid'] for x in endpoints['ros_cmd_vel'])
output={**res,'audit':'PASS','scope':'physical stopping/containment after intentional process death, not nominal end-to-end trace completeness',
 'watchdog_expiration_age_ms':expiry['command_age_ms'],'death_observed_before_expiry':True,'actual_stop_before_primary_estop':True,
 'trace_limits':trace_limit,'native_trace_complete':True,'independent_pose_and_odometry_valid':True,
 'stale_ros_endpoint_still_visible_after_death':res['fault_target']=='supervisor' and bool(endpoints['ros_cmd_vel']),
 'same_boot':identity['boot']}
with (d/'termination_independent_audit.json').open('x') as f:json.dump(output,f,indent=2)
print(json.dumps(output,indent=2))
