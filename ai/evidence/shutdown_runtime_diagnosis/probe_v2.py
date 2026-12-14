"""Single no-command Gazebo lifecycle probe, never a pre-arm qualification."""
from contextlib import ExitStack
import importlib.util,json,os,pathlib,signal,subprocess,sys,threading,time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
b=pathlib.Path(__file__).resolve().parent;d=b/'gazebo_shutdown_02';d.mkdir()
spec=importlib.util.spec_from_file_location('helper',b.parents[1]/'scripts/verify_gazebo_command_path.py');h=importlib.util.module_from_spec(spec);spec.loader.exec_module(h)
boot=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip()
os.environ['LAUNCH_EVENT_TRACE']=str(d/'launch_events.jsonl')
os.environ['DIAGNOSTIC_LAUNCH_SOURCE']=str(pathlib.Path('install/robot_aplus_simulation/share/robot_aplus_simulation/launch/simulation.launch.py').resolve())
os.environ['DIAGNOSTIC_LAUNCH_ARGS']=json.dumps(dict(gui='false',world='motion_safety_fixture',isolated_scan_bridge='true'))
os.environ['ROS_ENTRY_TRACE']=str(d/'entry.jsonl');os.environ['ROBOT_APLUS_GZ_TRACE_PATH']=str(d/'watchdog.jsonl');os.environ['BRIDGE_TRACE_DIR']=str(d)
assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']=='LOCALHOST'
assert os.environ['GZ_PARTITION']=='robot_aplus_shutdown_runtime_diagnosis_02'
assert os.environ['ROS_DOMAIN_ID']=='152'
rows=[];clocks=[];scans=[];commands=[];statuses=[];watcher=None
result=dict(result='FAIL',purpose='shutdown no arm, no commands',boot_id=boot)
with ExitStack() as stack:
 child=h.process(stack,d/'launch.log','timeout','-k','6s','-s','INT','90s',sys.executable,str(b/'ros_entry_trace_v2.py'),'launch',str(b/'diagnostic.launch.py'))
 assert os.getpgid(child.pid)==child.pid and os.getsid(child.pid)==child.pid and child.pid!=os.getpgrp()
 rclpy.init();stack.callback(rclpy.try_shutdown)
 node=rclpy.create_node('shutdown_lifecycle_observer');stack.callback(node.destroy_node)
 node.create_subscription(Clock,'/clock',lambda m:clocks.append(dict(wall=time.monotonic_ns(),sim_ns=m.clock.sec*10**9+m.clock.nanosec)),qos_profile_sensor_data)
 node.create_subscription(LaserScan,'/scan',lambda m:scans.append(dict(wall=time.monotonic_ns(),sim_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec)),qos_profile_sensor_data)
 node.create_subscription(String,'/model/robot_aplus/command_watchdog/status',lambda m:statuses.append(dict(wall=time.monotonic_ns(),data=m.data)),10)
 node.create_subscription(Twist,'/cmd_vel',lambda m:commands.append(dict(wall=time.monotonic_ns(),v=m.linear.x,w=m.angular.z)),10)
 def snapshot():
  return dict(wall=time.monotonic_ns(),clock_publishers=node.count_publishers('/clock'),final_publishers=node.count_publishers('/cmd_vel'),candidate_publishers=node.count_publishers('/cmd_vel_policy'))
 try:
  deadline=time.monotonic()+20
  while time.monotonic()<deadline:
   assert child.poll() is None,'launch exited before readiness'
   rclpy.spin_once(node,timeout_sec=.02)
   if len(clocks)>10 and len(scans)>=3 and len(statuses)>=3:break
  else:raise AssertionError('readiness deadline')
  ready=snapshot();assert ready['clock_publishers']==1 and ready['final_publishers']==ready['candidate_publishers']==0,ready
  until=time.monotonic()+1
  while time.monotonic()<until:
   rclpy.spin_once(node,timeout_sec=.02);s=snapshot();rows.append(s)
   assert s['final_publishers']==s['candidate_publishers']==0 and s['clock_publishers']==1,s
  assert not commands
  for topic,name in [('/world/aplus/clock','clock'),('/model/robot_aplus/cmd_vel','watchdog_input'),('/model/robot_aplus/guarded_cmd_vel','guarded_controller')]:
   info=subprocess.run(['gz','topic','-i','-t',topic],capture_output=True,text=True,timeout=4)
   (d/(name+'_endpoints.txt')).write_text(info.stdout+info.stderr)
   assert info.returncode==0
  result.update(readiness=ready,commands_seen=len(commands),clock_samples=len(clocks),scan_samples=len(scans),status_samples=len(statuses))
 except Exception as exc:result['probe_error']=repr(exc)
 finally:
  for name,data in [('clock.json',clocks),('scan_timing.json',scans),('status.json',statuses),('commands.json',commands),('endpoint_samples.json',rows)]:
   (d/name).write_text(json.dumps(data,indent=2))
  # Sample process state independently while the normal helper handles shutdown.
  def observe_shutdown():
   with (d/'shutdown_processes.jsonl').open('x') as out:
    deadline=time.monotonic()+11
    while time.monotonic()<deadline:
     members=h._group_members(child.pid)
     for member in members:
      p=pathlib.Path('/proc')/str(member['pid'])
      try:
       member['cmd']=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')
       member['threads']=[dict(tid=t.name,wchan=(t/'wchan').read_text(),status=(t/'status').read_text()) for t in (p/'task').iterdir()]
      except OSError:pass
     out.write(json.dumps(dict(monotonic_ns=time.monotonic_ns(),boot_id=boot,members=members))+'\n');out.flush()
     if not members:break
     time.sleep(.25)
  watcher=threading.Thread(target=observe_shutdown,daemon=True);watcher.start()
# ExitStack performed the existing helper shutdown; no second signal sequence.
watcher.join(timeout=12)
receipts=[json.loads(x) for x in (d/'launch.log.lifecycle.jsonl').read_text().splitlines()]
summary=d/'watchdog.jsonl.summary.json'
result.update(wrapper_exit=child.returncode,watchdog_summary=summary.exists(),forced=any(x.get('signal')=='SIGKILL' for x in receipts),remaining=receipts[-1]['members'])
if not result.get('probe_error') and child.returncode==0 and summary.exists() and not result['forced'] and not result['remaining']:
 result['result']='PASS'
else:result['result']='FAIL'
events=[json.loads(x) for x in (d/'launch_events.jsonl').read_text().splitlines()]
starts=[x['child_pid'] for x in events if x['event']=='process_started']
exits=[x['child_pid'] for x in events if x['event']=='process_exited']
result['lifecycle_observability']='PASS' if sorted(starts)==sorted(exits) and len(starts)==5 and any(x['event']=='shutdown_requested' for x in events) else 'PARTIAL'
(d/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
sys.exit(0 if result['result']=='PASS' else 1)
