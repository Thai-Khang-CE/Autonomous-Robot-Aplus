"""Bounded, no-Gazebo comparison of explicit single leader/group SIGINT requests."""
import importlib.util,json,os,pathlib,signal,subprocess,sys,time
b=pathlib.Path(__file__).resolve().parent;root=b/'signal_delivery';root.mkdir()
spec=importlib.util.spec_from_file_location('helper',b.parents[1]/'scripts/verify_gazebo_command_path.py');h=importlib.util.module_from_spec(spec);spec.loader.exec_module(h)
results=[]
for target,mode in [('leader','handled'),('group','handled'),('leader','default'),('group','default')]:
 d=root/f'{target}_{mode}';d.mkdir()
 env={**os.environ,'ROS_ENTRY_TRACE':str(d/'entry.jsonl'),'LAUNCH_EVENT_TRACE':str(d/'launch_events.jsonl'),'DIAGNOSTIC_LAUNCH_SOURCE':str(b/'signal_child.launch.py'),'DIAGNOSTIC_LAUNCH_ARGS':'{}','SIGNAL_CHILD_LOG':str(d/'child.jsonl'),'SIGNAL_CHILD_MODE':mode,'ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST','ROS_DOMAIN_ID':'153'}
 log=(d/'launch.log').open('x');child=subprocess.Popen(['timeout','-k','6s','-s','INT','90s',sys.executable,str(b/'ros_entry_trace_v2.py'),'launch',str(b/'diagnostic.launch.py')],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 assert os.getpgid(child.pid)==os.getsid(child.pid)==child.pid and child.pid!=os.getpgrp()
 child._lifecycle_path=d/'cleanup.jsonl'
 try:
  deadline=time.monotonic()+7
  while not (d/'child.jsonl').exists() and time.monotonic()<deadline:
   assert child.poll() is None;time.sleep(.01)
  assert (d/'child.jsonl').exists()
  entry=json.loads((d/'entry.jsonl').read_text().splitlines()[0]);leader=entry['pid']
  stat=pathlib.Path(f'/proc/{leader}/stat').read_text().rsplit(')',1)[1].split()
  assert int(stat[1])==child.pid and int(stat[2])==child.pid
  trigger=dict(event='requested_sigint',monotonic_ns=time.monotonic_ns(),target=target,target_pid=leader if target=='leader' else child.pid,leader_start_ticks=stat[19],wrapper_pid=child.pid,boot_id=entry['boot_id'])
  (d/'trigger.json').write_text(json.dumps(trigger,indent=2))
  if target=='leader':os.kill(leader,signal.SIGINT)
  else:os.killpg(child.pid,signal.SIGINT)
  code=child.wait(timeout=7)
  members=h._group_members(child.pid)
  assert not any(x['state']!='Z' for x in members)
  events=[json.loads(x) for x in (d/'launch_events.jsonl').read_text().splitlines()]
  exits=[x for x in events if x['event']=='process_exited'];assert len(exits)==1
  assert any(x['event']=='shutdown_requested' for x in events)
  data=[json.loads(x) for x in (d/'child.jsonl').read_text().splitlines()]
  expected=0 if mode=='handled' else -signal.SIGINT
  assert exits[0]['returncode']==expected
  assert code==0
  result=dict(case=d.name,fixture_result='PASS',wrapper_exit=code,child_exit=exits[0]['returncode'],handler_entries=sum(x['event']=='handler_entry' for x in data),summary=any(x['event']=='summary' for x in data),remaining=members)
  if target=='leader' and mode=='handled':assert result['handler_entries']==1
  if mode=='default':assert not result['summary'] and result['handler_entries']==0
  results.append(result);print(json.dumps(result),flush=True)
 finally:
  if child.poll() is None:h.stop(child)
  log.close()
 (root/'summary.json').write_text(json.dumps(dict(result='PASS',scope='controlled dummy behavior only, no inference about RSP actual handler or signal sender',runs=results),indent=2))
