"""Two bounded signal observations of actual RSP, with native signal/disposition tracing."""
import importlib.util,json,os,pathlib,signal,subprocess,sys,time
import rclpy
b=pathlib.Path(__file__).resolve().parent;support=b.parent/'shutdown_runtime_diagnosis'
strace=pathlib.Path('../audit_sandbox/diagnostic_tools/strace/unpacked/usr/bin/strace').resolve()
spec=importlib.util.spec_from_file_location('helper',b.parents[1]/'scripts/verify_gazebo_command_path.py');h=importlib.util.module_from_spec(spec);spec.loader.exec_module(h)
results=[]
def identity(pid):
 p=pathlib.Path(f'/proc/{pid}');parts=(p/'stat').read_text().rsplit(')',1)[1].split()
 return dict(pid=pid,ppid=int(parts[1]),pgid=int(parts[2]),sid=int(parts[3]),start_ticks=parts[19],status=(p/'status').read_text(),cmd=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace'))
def tracer_processes(path):
 found=[]
 for p in pathlib.Path('/proc').iterdir():
  if not p.name.isdigit():continue
  try:
   cmd=(p/'cmdline').read_bytes()
   if str(strace).encode() in cmd and str(path).encode() in cmd:found.append(identity(int(p.name)))
  except OSError:pass
 return found
for index,target in enumerate(['verified_owner']):
 d=b/f'rsp_{target}';d.mkdir();native=d/'native.log'
 env={**os.environ,'ROS_ENTRY_TRACE':str(d/'entry.jsonl'),'LAUNCH_EVENT_TRACE':str(d/'launch_events.jsonl'),'DIAGNOSTIC_LAUNCH_SOURCE':str(b/'rsp.launch.py'),'DIAGNOSTIC_LAUNCH_ARGS':'{}','ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST','ROS_DOMAIN_ID':str(157+index),'ROBOT_APLUS_TRACE_FIXTURE':str(d)}
 env.pop('ROS_STATIC_PEERS',None)
 cmd=[str(strace),'--daemonize=session','-f','-ttt','-T','-o',str(native),'-e','trace=execve,clone,clone3,fork,vfork,rt_sigaction,rt_sigprocmask,rt_sigreturn,wait4,waitid,pidfd_send_signal,kill,tgkill,tkill,exit,exit_group','-e','signal=SIGINT,SIGTERM,SIGCHLD','timeout','-k','6s','-s','INT','90s',sys.executable,str(support/'ros_entry_trace_v2.py'),'launch',str(support/'diagnostic.launch.py')]
 (d/'command.json').write_text(json.dumps(cmd,indent=2))
 out=(d/'launch.log').open('x');child=subprocess.Popen(cmd,env=env,stdout=out,stderr=subprocess.STDOUT,start_new_session=True);child._lifecycle_path=d/'cleanup.jsonl';child._shutdown_boot_id=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip();child._group_start_ticks=next(x['start_ticks'] for x in h._group_members(child.pid) if x['pid']==child.pid);child._shutdown_command=(sys.executable,str(support/'ros_entry_trace_v2.py'),'launch',str(support/'diagnostic.launch.py'))
 rclpy.init(domain_id=157+index);node=rclpy.create_node('rsp_signal_fixture_observer')
 try:
  deadline=time.monotonic()+15
  while time.monotonic()<deadline:
   assert child.poll() is None,'ROS launch exited before ready'
   if 'Robot initialized' in (d/'launch.log').read_text() and (d/'launch_events.jsonl').exists():break
   time.sleep(.02)
  else:raise AssertionError('RSP readiness deadline')
  events=[json.loads(x) for x in (d/'launch_events.jsonl').read_text().splitlines()]
  start,=[e for e in events if e['event']=='process_started'];rsp=start['child_pid']
  entry=json.loads((d/'entry.jsonl').read_text().splitlines()[0]);leader=entry['pid']
  deadline=time.monotonic()+3
  while time.monotonic()<deadline:
   rclpy.spin_once(node,timeout_sec=.02)
   if node.count_publishers('/tf_static')==1:break
  graph={topic:node.count_publishers(topic) for topic in ['/cmd_vel','/cmd_vel_policy','/tf_static']}
  assert graph=={'/cmd_vel':0,'/cmd_vel_policy':0,'/tf_static':1},graph
  assert os.getpgid(child.pid)==os.getsid(child.pid)==child.pid and child.pid!=os.getpgrp()
  processes=dict(harness=identity(os.getpid()),wrapper=identity(child.pid),leader=identity(leader),rsp=identity(rsp),tracers=tracer_processes(native))
  assert len(processes['tracers'])==1
  assert processes['tracers'][0]['sid']!=child.pid and processes['tracers'][0]['pgid']!=child.pid
  assert processes['rsp']['pgid']==child.pid and processes['leader']['ppid']==child.pid
  (d/'processes_before.json').write_text(json.dumps(processes,indent=2));(d/'graph.json').write_text(json.dumps(graph,indent=2))
  before=dict(monotonic_before_ns=time.monotonic_ns(),realtime_ns=time.time_ns(),monotonic_after_ns=time.monotonic_ns())
  trigger=dict(target=target,harness_pid=os.getpid(),wrapper_pid=child.pid,leader_pid=leader,rsp_pid=rsp,monotonic_ns=time.monotonic_ns(),clock_pair=before,boot_id=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip())
  (d/'trigger.json').write_text(json.dumps(trigger,indent=2))
  h.stop(child)
  code=child.returncode
  deadline=time.monotonic()+3
  while tracer_processes(native) and time.monotonic()<deadline:time.sleep(.02)
  text=native.read_text();events=[json.loads(x) for x in (d/'launch_events.jsonl').read_text().splitlines()]
  exited,=[e for e in events if e['event']=='process_exited']
  assert exited['child_pid']==rsp
  assert f'execve("/opt/ros/jazzy/lib/robot_state_publisher/robot_state_publisher"' in text
  assert any(line.startswith(str(rsp)+' ') and '--- SIGINT ' in line for line in text.splitlines()),'native trace lacks RSP signal'
  signals=[line for line in text.splitlines() if line.startswith(str(rsp)+' ') and '--- SIGINT ' in line]
  assert len(signals)==1 and f'si_pid={leader}' in signals[0],signals
  assert not any(line.startswith(str(child.pid)+' ') and '--- SIGINT ' in line for line in text.splitlines())
  assert not h._group_members(child.pid)
  assert not tracer_processes(native)
  result=dict(case=target,observability='PASS',wrapper_exit=code,rsp_exit=exited['returncode'],clean_exit='PASS' if exited['returncode']==0 and code==0 else 'FAIL',graph=graph,rsp_pid=rsp,leader_pid=leader,harness_pid=os.getpid(),tracer_exited=True,group_empty=True)
  (d/'summary.json').write_text(json.dumps(result,indent=2));results.append(result);print(json.dumps(result),flush=True)
 finally:
  if child.poll() is None:h.stop(child)
  node.destroy_node();rclpy.try_shutdown();out.close()
 (b/'verified_owner_outcomes.json').write_text(json.dumps(results,indent=2))
 if result['clean_exit']=='FAIL':break
if False:
 results.append(dict(case='group',observability='NOT RUN',reason='stopped_after_first_nonzero_RSP_exit'));(b/'verified_owner_outcomes.json').write_text(json.dumps(results,indent=2))
