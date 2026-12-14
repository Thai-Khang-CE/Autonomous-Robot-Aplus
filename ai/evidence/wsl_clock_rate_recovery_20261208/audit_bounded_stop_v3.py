"""Audit bounded E-stop records without running ROS or issuing commands."""
import ast
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import struct
import sys

ROOT=Path('/home/nvviet05/robot_aplus_ws/repo')
d=Path(sys.argv[1]).resolve()
read=lambda name:json.loads((d/name).read_text())
rows=lambda name:[json.loads(line) for line in (d/name).read_text().splitlines()]
sha=lambda path:hashlib.sha256(Path(path).read_bytes()).hexdigest()
result=read('result.json'); config=read('run_config.json'); arm=read('arm.json')
assert result['pass'] and int((d/'probe_exit.txt').read_text())==0
assert result['phase'] in ('moving_stop','bounded_navigation')
assert 0<result['policy_active_wall_s']<=.8
assert config['stop_time_wall_s']==.85
cap_prefix='worker' if result['algorithm'] else 'pulse'
assert config[cap_prefix+'_linear_cap_mps']==.02 and config[cap_prefix+'_angular_cap_radps']==.04
assert arm['success'] and arm['clock_epoch']==result['clock_epoch']
assert config['fixture_fingerprint']==json.loads((d.parent/'fixture_preflight_02/approved_policy_fixture.json').read_text())
source_paths={
 'verify_policy_navigation.py':'ai/scripts/verify_policy_navigation.py',
 'ros_policy_worker.py':'ai/src/robot_aplus_rl/ros_policy_worker.py',
 'ros_policy_inputs.py':'ai/src/robot_aplus_rl/ros_policy_inputs.py',
 'ros_command_supervisor.py':'ai/src/robot_aplus_rl/ros_command_supervisor.py',
 'diagnostic_ptrace.py':'ai/src/robot_aplus_rl/diagnostic_ptrace.py',
 'ros_shutdown.py':'ai/src/robot_aplus_rl/ros_shutdown.py',
 'policy_trace.py':'ai/src/robot_aplus_rl/policy_trace.py',
 'gz_clock_topology_monitor.py':'ai/src/robot_aplus_rl/gz_clock_topology_monitor.py',
 'record_gazebo_clock.py':'ai/scripts/record_gazebo_clock.py',
 'independent_gazebo_abort.py':'ai/scripts/independent_gazebo_abort.py',
 'independent_abort.py':'ai/src/robot_aplus_rl/independent_abort.py',
 'simulation.launch.py':'src/robot_aplus_simulation/launch/simulation.launch.py',
 'simulation.urdf.xacro':'src/robot_aplus_simulation/urdf/simulation.urdf.xacro',
 'motion_safety_fixture.sdf':'src/robot_aplus_simulation/worlds/motion_safety_fixture.sdf',
 'bridge.yaml':'src/robot_aplus_simulation/config/bridge.yaml',
 'bridge_policy_command.yaml':'src/robot_aplus_simulation/config/bridge_policy_command.yaml',
 'bridge_policy_feedback.yaml':'src/robot_aplus_simulation/config/bridge_policy_feedback.yaml',
 'supervisor_fastdds_loopback.xml':'src/robot_aplus_simulation/config/supervisor_fastdds_loopback.xml',
}
for key,path in source_paths.items():assert sha(ROOT/path)==config['fixture_fingerprint'][key],path
identity=read('supervisor_identity.json'); plugin=read('loaded_plugin_identity.json')
owner=read('owner_at_gate.json'); owner_pub,=owner['ros_cmd_vel']
assert owner_pub['node']=='command_safety_supervisor' and owner_pub['gid']==identity['gid']
assert owner['supervisor_pid']==identity['pid'] and owner['supervisor_exit'] is None
assert sha(plugin['mapped_library_path'])==plugin['mapped_library_sha256']==config['fixture_fingerprint']['libcommand_watchdog.so']
assert sha(Path(plugin['mapped_library_path']).with_name('libfixture_shutdown.so'))==config['fixture_fingerprint']['libfixture_shutdown.so']
bridge_identity=read('command_bridge_identity.json')
assert sha(bridge_identity['process']['exe'])==config['fixture_fingerprint']['parameter_bridge']
assert read('supervisor_transport.json')['process_profile_matches']
assert not read('supervisor_transport.json')['dds_shm_mappings']
for name in ['watchdog_input','guarded_controller']:
 assert (d/f'gazebo_{name}_before_stop.txt').read_text().split('Subscribers',1)[0].count('tcp://')==1
for snap in read('endpoint_samples.json'):
 pubs=snap['ros_cmd_vel']
 assert len(pubs)<=1
 if pubs:assert pubs[0]['gid']==identity['gid'] and pubs[0]['node'] in ('command_safety_supervisor','_NODE_NAME_UNKNOWN_')
 # Unknown metadata cannot authorize: owner_at_gate and arm events validate actual identity separately.
 assert len(snap['ros_clock'])<=1
sup=rows('supervisor.jsonl'); wd=rows('watchdog.jsonl')
assert all(row['boot_id']==identity['boot'] for row in sup+wd)
assert all(row['clock']=='CLOCK_MONOTONIC' for row in wd)
assert all(row['epoch']==result['clock_epoch'] for row in wd)
assert [row['sequence'] for row in wd]==list(range(1,len(wd)+1))
assert not any(row['event'] in ('watchdog_expired','simulator_stalled') for row in wd)
arms=[row for row in sup if row['event']=='arm_transition']
assert len(arms)==1 and arms[0]['accepted']
assert arms[0]['epoch']==result['clock_epoch']
calls={row['sequence']:row for row in sup if row['event']=='cmd_vel_publish_call'}
returns={row['sequence']:row for row in sup if row['event']=='cmd_vel_publish_return'}
assert calls.keys()==returns.keys()==set(range(1,max(calls)+1))
for name,stream in [('supervisor',sup),('watchdog',wd)]:
 summary=read(name+'.jsonl.summary.json')
 assert summary['dropped']==0 and summary['boot_id']==identity['boot']
 if name=='supervisor':assert summary['completed'] and summary['error'] is None and summary['written']==len(stream)
 else:assert summary['writer_joined'] and summary['written_through_sequence']==stream[-1]['sequence']
bridge,=list(d.glob('bridge-*.bin'))
frames=[f for f in struct.iter_unpack('=5Q',bridge.read_bytes()) if any(f)]
assert [f[0] for f in frames]==list(range(1,len(frames)+1))
codes=[f[3] for f in frames]
assert codes[:2]==[1,2] and 12 in codes
assert [c for c in codes[2:] if c not in (9,12)]==[3,4,5,6,7,8]*codes.count(3)
assert codes.count(3)>0
assert identity['boot'] in (d/'launch.log').read_text() and 'dropped=0' in (d/'launch.log').read_text()
stop=read('event_timeline.json'); trigger=read('stop_trigger.json')
fault=stop['trigger_monotonic_wall']
assert trigger['event_id']==stop['event_id'] and trigger['clock_epoch']==result['clock_epoch']
assert fault==trigger['monotonic_wall']==result['fault_wall']
assert fault<=stop['downstream_received_wall']<=stop['confirmed_stopped_ground_wall']
assert fault<=stop['supervisor_detected_wall']<=stop['zero_published_wall']<=stop['zero_observed_ros_wall']
receipt,=[row for row in wd if row['event']=='stop_request_received' and row['state']==stop['event_id']]
# OnStopEvent samples trace time before stop_received_wall_; status is rounded to 6 decimals.
assert fault<=receipt['monotonic_ns']/1e9<=stop['downstream_received_wall']+.5e-6
assert receipt['pid']==plugin['process_identity']['pid']
with (d/'gazebo_pose.csv').open() as f:truth=[(float(x['sim']),float(x['wall']),float(x['x']),float(x['y']),x['state'],x['wheel_targets_zero']=='True',float(x['yaw'])) for x in csv.DictReader(f)]
with (d/'odometry.csv').open() as f:odom=[tuple(float(x[k]) for k in ('sim','wall','x','y','vx','yaw','yaw_rate')) for x in csv.DictReader(f)]
with (d/'accepted_commands.csv').open() as f:final=list(csv.DictReader(f))
assert final and result['accepted_nonzero_count']>0
assert sum(float(x['vx'])!=0 or float(x['yaw_rate'])!=0 for x in final)==result['accepted_nonzero_count']
assert all(0<=float(x['vx'])<=.02+1e-9 and abs(float(x['yaw_rate']))<=.04+1e-9 for x in final)
assert all(float(x['vx'])==float(x['yaw_rate'])==0 for x in final if float(x['receipt_wall'])>=stop['zero_observed_ros_wall'])
assert all(x[5] for x in truth if x[1]>=stop['downstream_received_wall'] and x[4]=='emergency_stop')
# Recalculate the existing documented stop contract from raw poses and odometry.
fn=next(x for x in ast.parse((ROOT/'ai/scripts/verify_policy_navigation.py').read_text()).body if isinstance(x,ast.FunctionDef) and x.name=='verify_stopping')
ns=dict(math=math,STOP_SPEED=.003,ANGULAR_STOP_SPEED=.005,DWELL=.20,STOP_TIME=.85,STOP_DISTANCE=.04,ANGULAR_STOP_ROTATION=.03)
exec(compile(ast.Module(body=[fn],type_ignores=[]),'raw_stop_contract','exec'),ns)
metrics=ns['verify_stopping'](truth,odom,fault)
for key,value in metrics.items():assert abs(value-result[key])<1e-9,key
assert max(metrics['stop_gazebo_wall_s'],metrics['stop_odom_wall_s'])<=.85
if result['algorithm']:
 assert sha(config['checkpoint'])==config['checkpoint_sha256']==result['checkpoint_sha256']
 worker=read('worker_identity.json'); w=rows('worker.jsonl'); summary=read('worker.jsonl.summary.json')
 assert worker['pid']!=identity['pid'] and worker['boot']==identity['boot']
 assert all(row['pid']==worker['pid'] and row['boot_id']==worker['boot'] for row in w)
 assert summary['completed'] and summary['dropped']==0 and summary['error'] is None and summary['written']==len(w)
abort=rows('external_abort.jsonl'); ready=read('external_abort_ready.json'); schedule=read('external_abort_schedule.json')
assert ready['transport']=='gazebo_native' and ready['warmup_success']
reply,=[row for row in abort if row['event']=='stop_request_return']
assert reply['success'] and reply['response_data'] and reply['event_id']==schedule['event_id']
assert all(row['boot_id']==identity['boot'] and row['clock']=='CLOCK_MONOTONIC' for row in abort)
assert stop['confirmed_stopped_ground_wall']<reply['requested_ns']/1e9
for path in d.glob('*.log.lifecycle.jsonl'):
 lifecycle=[json.loads(line) for line in path.read_text().splitlines()]
 assert lifecycle[-1]['event']=='cleanup_complete' and not lifecycle[-1]['members'],path
 assert not any(row.get('signal')=='SIGKILL' for row in lifecycle),path
launch=rows('launch.log.lifecycle.jsonl')
assert launch[-1]['returncode']==0 and sum(x['event']=='fixture_server_exited' for x in launch)==1
assert 'process has died' not in (d/'launch.log').read_text()
summary=dict(result='PASS',run=d.name,phase=result['phase'],algorithm=result['algorithm'],epoch=result['clock_epoch'],
 direct_correlated_estop_before_measured_stop=True,actual_motion=True,explicit_arm_count=1,
 gazebo_stop_s=metrics['stop_gazebo_wall_s'],odometry_stop_s=metrics['stop_odom_wall_s'],
 active_window_s=result['policy_active_wall_s'],nonzero_final=result['accepted_nonzero_count'],
 goal_reached=result['goal_reached'],initial_goal_distance_m=result['initial_goal_distance_m'],final_goal_distance_m=result['final_goal_distance_m'],
 max_lease_age_ms=max(x['command_age_ms'] for x in wd if x['event']=='command_receive'),
 bridge_callbacks=codes.count(3),same_boot=identity['boot'],source_fingerprint_matches_current=True,
 trigger_to_downstream_receipt_s=stop['downstream_received_wall']-fault,
 measured_stop_before_independent_fallback=True,trace_dropped=0,cooperative_shutdown=True)
with (d/'bounded_stop_independent_audit.json').open('x') as f:json.dump(summary,f,indent=2)
print(json.dumps(summary,indent=2))
