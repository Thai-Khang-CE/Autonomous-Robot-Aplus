import json,os,sys,time,subprocess
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from robot_aplus_rl.command_owner_identity import publisher_gid,process_identity,is_authorized_endpoint
d=Path(sys.argv[1])
if len(sys.argv)>2:
 rclpy.init();n=rclpy.create_node('command_safety_supervisor')
 p=n.create_publisher(Twist,'/cmd_vel',1)
 with (d/'fixture_identity.json').open('x') as f:json.dump(dict(gid=publisher_gid(p),**process_identity(os.getpid())),f)
 try:
  while True:rclpy.spin_once(n,timeout_sec=.02)
 except KeyboardInterrupt:pass
 finally:n.destroy_node();rclpy.try_shutdown()
 sys.exit()
rclpy.init();n=rclpy.create_node('identity_observer')
child=subprocess.Popen([sys.executable,__file__,str(d),'child'],stdout=(d/'child.log').open('x'),stderr=subprocess.STDOUT)
rows=[]; result={}
try:
 deadline=time.monotonic()+8
 while time.monotonic()<deadline:
  rclpy.spin_once(n,timeout_sec=.002)
  endpoints=[dict(node=x.node_name,namespace=x.node_namespace,type=x.topic_type,gid=bytes(x.endpoint_gid).hex(),qos=str(x.qos_profile)) for x in n.get_publishers_info_by_topic('/cmd_vel')]
  rows.append(dict(wall=time.monotonic(),endpoints=endpoints))
  if (d/'fixture_identity.json').exists():
   try:identity=json.loads((d/'fixture_identity.json').read_text())
   except ValueError:continue
   if is_authorized_endpoint(endpoints,identity['gid']):
    result['verified']=True;break
 assert result.get('verified'), 'identity not established'
 expected=identity['gid']
 # Endpoint from a different live publisher must close the gate.
 rogue=n.create_publisher(Twist,'/cmd_vel',1)
 assert not is_authorized_endpoint([*endpoints,dict(node='identity_observer',namespace='/',type='geometry_msgs/msg/Twist',gid=publisher_gid(rogue))],expected)
 result['different_publisher_rejected']=True
 n.destroy_publisher(rogue)
 child.send_signal(2);child.wait(timeout=5)
 result['dead_process_rejected']=child.poll() is not None
 result['unknown_seen']=any(e['node']=='_NODE_NAME_UNKNOWN_' for row in rows for e in row['endpoints'])
 result['gid']=expected
 result['process']=identity
finally:
 if child.poll() is None:child.send_signal(2);child.wait(timeout=5)
 (d/'graph_snapshots.json').write_text(json.dumps(rows,indent=2))
 (d/'fixture_result.json').write_text(json.dumps(result,indent=2))
 n.destroy_node();rclpy.try_shutdown()
