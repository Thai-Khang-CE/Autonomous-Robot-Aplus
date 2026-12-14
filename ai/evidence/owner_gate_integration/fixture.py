import json,os,signal,subprocess,sys,time
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from robot_aplus_rl.command_owner_identity import process_identity,is_current_process,is_authorized_endpoint
d=Path(sys.argv[1]);d.mkdir()
rclpy.init();n=rclpy.create_node('owner_fixture_probe')
snapshots=[];result={}
def endpoints():
 return [dict(node=e.node_name,namespace=e.node_namespace,type=e.topic_type,gid=bytes(e.endpoint_gid).hex(),qos=str(e.qos_profile)) for e in n.get_publishers_info_by_topic('/cmd_vel')]
def wait(check):
 end=time.monotonic()+8
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.01)
  s=endpoints();snapshots.append(dict(wall=time.monotonic(),endpoints=s))
  if check(s):return s
 raise TimeoutError('fixture discovery deadline')
env=dict(os.environ,ROBOT_APLUS_OWNER_IDENTITY=str(d.resolve()/'identity.json'),AP_OWNER_MARKER='/sys/kernel/tracing/invalid/trace_marker')
child=subprocess.Popen([sys.executable,'-m','robot_aplus_rl.ros_command_supervisor'],env=env,stdout=(d/'supervisor.log').open('x'),stderr=subprocess.STDOUT,start_new_session=True)
try:
 wait(lambda s:(d/'identity.json').exists())
 identity=json.loads((d/'identity.json').read_text())
 known=wait(lambda s:is_authorized_endpoint(s,identity['gid']))
 assert child.poll() is None and is_current_process(child.pid,identity)
 result['normal_user_supervisor_initialization']=True
 result['privileged_marker_unused']=True
 result['gid']=identity['gid'];result['identity']=identity
 rogue=n.create_publisher(Twist,'/cmd_vel',1)
 bad=wait(lambda s:len(s)==2)
 assert not is_authorized_endpoint(bad,identity['gid'])
 result['actual_duplicate_rejected']=True
 n.destroy_publisher(rogue)
 wait(lambda s:is_authorized_endpoint(s,identity['gid']))
 assert not is_authorized_endpoint([{**known[0],'node':'_NODE_NAME_UNKNOWN_'}],identity['gid'])
 result['unknown_rejected']=True
 assert not is_current_process(child.pid,{**identity,'start_ticks':'0'})
 result['stale_start_rejected']=True
 os.killpg(child.pid,signal.SIGINT);child.wait(timeout=7)
 assert not is_current_process(child.pid,identity)
 result['dead_process_rejected']=True
 result['pass']=True
finally:
 if child.poll() is None:
  os.killpg(child.pid,signal.SIGINT)
  try:child.wait(timeout=7)
  except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=3)
 (d/'snapshots.json').write_text(json.dumps(snapshots,indent=2))
 (d/'result.json').write_text(json.dumps(result,indent=2))
 n.destroy_node();rclpy.try_shutdown()
print(json.dumps(result))
