import csv,json,os,signal,subprocess,time,statistics
from pathlib import Path
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from gz.msgs10.laserscan_pb2 import LaserScan as GzLaserScan
from gz.msgs10.clock_pb2 import Clock as GzClock
from gz.transport13 import Node as GzNode
OUT=Path(__file__).resolve().parent
ENV=os.environ.copy()
ENV["ROS_DOMAIN_ID"]="225"; ENV["ROS_AUTOMATIC_DISCOVERY_RANGE"]="LOCALHOST"
ENV["GZ_PARTITION"]="robot_aplus_supervisor_no_motion_20261207_02"
ENV["RMW_IMPLEMENTATION"]="rmw_fastrtps_cpp"
ENV["PYTHONPATH"]="/home/nvviet05/robot_aplus_ws/repo/ai/src:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"
profile="/tmp/robot_aplus_b1b_review_20261207/install/robot_aplus_simulation/share/robot_aplus_simulation/config/supervisor_fastdds_loopback.xml"
ENV["FASTRTPS_DEFAULT_PROFILES_FILE"]=profile
for key in ("FASTDDS_DEFAULT_PROFILES_FILE","FASTDDS_ENVIRONMENT_FILE","SKIP_DEFAULT_XML"): ENV.pop(key,None)
os.environ.update(ENV)
ros_scans=[]; gz_scans=[]; ros_clocks=[]; gz_clocks=[]; odom=[]; watchdog=[]; final_cmds=[]
class Observer(Node):
 def __init__(self):
  super().__init__("supervisor_no_motion_observer")
  self.create_subscription(LaserScan,"/scan",self.scan_cb,10)
  self.create_subscription(RosClock,"/clock",self.clock_cb,10)
  self.create_subscription(Odometry,"/odom",self.odom_cb,10)
  self.create_subscription(String,"/model/robot_aplus/command_watchdog/status",self.status_cb,10)
  self.create_subscription(Twist,"/cmd_vel",self.cmd_cb,10)
 def scan_cb(self,m): ros_scans.append((time.monotonic_ns(),int(m.header.stamp.sec)*1000000000+int(m.header.stamp.nanosec),len(m.ranges)))
 def clock_cb(self,m): ros_clocks.append((time.monotonic_ns(),int(m.clock.sec)*1000000000+int(m.clock.nanosec)))
 def odom_cb(self,m): odom.append((time.monotonic_ns(),m.pose.pose.position.x,m.pose.pose.position.y,m.twist.twist.linear.x,m.twist.twist.angular.z))
 def status_cb(self,m): watchdog.append((time.monotonic_ns(),m.data))
 def cmd_cb(self,m): final_cmds.append((time.monotonic_ns(),float(m.linear.x),float(m.angular.z)))
def gap(rows): return [(b[0]-a[0])/1e6 for a,b in zip(rows,rows[1:])]
def stop_group(p):
 if p is None: return None
 if p.poll() is None:
  try: os.killpg(p.pid,signal.SIGINT)
  except ProcessLookupError: pass
  try: p.wait(timeout=6)
  except subprocess.TimeoutExpired:
   try: os.killpg(p.pid,signal.SIGTERM)
   except ProcessLookupError: pass
   try: p.wait(timeout=2)
   except subprocess.TimeoutExpired:
    try: os.killpg(p.pid,signal.SIGKILL)
    except ProcessLookupError: pass
    p.wait(timeout=2)
 rc=p.poll()
 try: os.killpg(p.pid,0); alive=True; os.killpg(p.pid,signal.SIGKILL)
 except ProcessLookupError: alive=False
 return {"returncode":rc,"process_group_remains":alive}
launch_log=open(OUT/"launch.log","wb"); supervisor_log=open(OUT/"supervisor.log","wb")
launch=subprocess.Popen(["ros2","launch","robot_aplus_simulation","simulation.launch.py","world:=motion_safety_fixture","gui:=false","spawn_robot:=true","isolated_scan_bridge:=true","isolated_command_bridge:=true"],env=ENV,stdout=launch_log,stderr=subprocess.STDOUT,start_new_session=True)
supervisor=None; observer=None; gz_node=None; exception=None
try:
 rclpy.init(); observer=Observer(); gz_node=GzNode()
 def gz_scan_cb(m):
  s=m.header.stamp; gz_scans.append((time.monotonic_ns(),int(s.sec)*1000000000+int(s.nsec),int(m.count)))
 def gz_clock_cb(m): gz_clocks.append((time.monotonic_ns(),int(m.sim.sec)*1000000000+int(m.sim.nsec)))
 assert gz_node.subscribe(GzLaserScan,"/lidar",gz_scan_cb)
 assert gz_node.subscribe(GzClock,"/world/aplus/clock",gz_clock_cb)
 ready_deadline=time.monotonic()+12
 while time.monotonic()<ready_deadline and not ros_scans and launch.poll() is None:
  rclpy.spin_once(observer,timeout_sec=.05)
 if not ros_scans: raise RuntimeError("robot scan bridge did not become ready")
 supervisor=subprocess.Popen(["/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python","-m","robot_aplus_rl.ros_command_supervisor"],env=ENV,stdout=supervisor_log,stderr=subprocess.STDOUT,start_new_session=True)
 graph=[]
 def graph_sample():
  pubs=observer.get_publishers_info_by_topic("/cmd_vel")
  policies=observer.get_publishers_info_by_topic("/cmd_vel_policy")
  subs=observer.get_subscriptions_info_by_topic("/cmd_vel")
  graph.append({"monotonic_ns":time.monotonic_ns(),"cmd_vel_publishers":[{"node":p.node_name,"namespace":p.node_namespace,"gid":bytes(p.endpoint_gid).hex()} for p in pubs],"cmd_vel_publisher_count":len(pubs),"cmd_vel_subscriber_count":len(subs),"cmd_vel_policy_publisher_count":len(policies)})
 deadline=time.monotonic()+15; next_graph=0; stable_owner=False
 while time.monotonic()<deadline:
  if launch.poll() is not None or supervisor.poll() is not None: raise RuntimeError("launch or supervisor exited")
  rclpy.spin_once(observer,timeout_sec=.05)
  if time.monotonic()>=next_graph:
   graph_sample(); next_graph=time.monotonic()+.25; row=graph[-1]
   stable_owner=(row["cmd_vel_publisher_count"]==1 and len(row["cmd_vel_publishers"])==1 and row["cmd_vel_publishers"][0]["node"]=="command_safety_supervisor" and row["cmd_vel_policy_publisher_count"]==0 and row["cmd_vel_subscriber_count"]==1)
  if stable_owner and len(final_cmds)>=5: break
 if not stable_owner: raise RuntimeError("supervisor owner or no-worker gate was not stable")
 # The supervisor is intentionally left disarmed: there is no candidate publisher and no arm call.
 end=time.monotonic()+7
 while time.monotonic()<end and launch.poll() is None and supervisor.poll() is None:
  rclpy.spin_once(observer,timeout_sec=.05)
  if time.monotonic()>=next_graph: graph_sample(); next_graph=time.monotonic()+.25
  if any(x!=0 or z!=0 for _,x,z in final_cmds): raise RuntimeError("nonzero final command observed")
 graph_sample()
except BaseException as exc: exception=repr(exc)
finally:
 supervisor_stop=stop_group(supervisor); launch_stop=stop_group(launch)
 if gz_node:
  try: gz_node.unsubscribe("/lidar"); gz_node.unsubscribe("/world/aplus/clock")
  except Exception: pass
 if observer:
  try: observer.destroy_node()
  except Exception: pass
 try: rclpy.shutdown()
 except Exception: pass
 supervisor_log.close(); launch_log.close()
for name,headers,rows in [
 ("scan_ros.csv",["receipt_monotonic_ns","scan_sim_time_ns","ray_count"],ros_scans),
 ("scan_gazebo.csv",["receipt_monotonic_ns","scan_sim_time_ns","ray_count"],gz_scans),
 ("clock_ros.csv",["receipt_monotonic_ns","sim_time_ns"],ros_clocks),
 ("clock_gazebo.csv",["receipt_monotonic_ns","sim_time_ns"],gz_clocks),
 ("odom.csv",["receipt_monotonic_ns","x","y","linear_x","angular_z"],odom),
 ("watchdog_status.csv",["receipt_monotonic_ns","status"],watchdog),
 ("final_cmd_zero.csv",["receipt_monotonic_ns","linear_x","angular_z"],final_cmds)]:
 with open(OUT/name,"x",newline="") as f:
  w=csv.writer(f); w.writerow(headers); w.writerows(rows)
with open(OUT/"ros_endpoints.jsonl","x") as f:
 for row in graph: f.write(json.dumps(row,separators=(",",":"))+"\n")
gz_by_stamp={}
for row in gz_scans: gz_by_stamp.setdefault(row[1],[]).append(row)
matched=[]
for row in ros_scans:
 c=gz_by_stamp.get(row[1],[])
 if len(c)==1: matched.append(row[0]-c[0][0])
rg=gap(ros_scans); gg=gap(gz_scans); rc=gap(ros_clocks); gc=gap(gz_clocks)
owners=[x for r in graph for x in r["cmd_vel_publishers"]]
pubcounts=[r["cmd_vel_publisher_count"] for r in graph]
summary={"result":"PASS" if exception is None and len(ros_scans)>=20 and len(gz_scans)>=20 and pubcounts and min(pubcounts)==max(pubcounts)==1 and all(x["node"]=="command_safety_supervisor" for x in owners) and all(r["cmd_vel_policy_publisher_count"]==0 for r in graph) and final_cmds and all(x==0 and z==0 for _,x,z in final_cmds) and not launch_stop["process_group_remains"] and not supervisor_stop["process_group_remains"] else "INCOMPLETE","phase":"supervisor active but disarmed; no policy worker/candidate and no arm request","ros_domain_id":225,"gz_partition":ENV["GZ_PARTITION"],"boot_id":Path("/proc/sys/kernel/random/boot_id").read_text().strip(),"rmw":ENV["RMW_IMPLEMENTATION"],"exception":exception,"scan_ros_count":len(ros_scans),"scan_gazebo_count":len(gz_scans),"ros_scan_gap_max_ms":max(rg) if rg else None,"ros_scan_gap_median_ms":statistics.median(rg) if rg else None,"gazebo_scan_gap_max_ms":max(gg) if gg else None,"gazebo_scan_gap_median_ms":statistics.median(gg) if gg else None,"ros_clock_gap_max_ms":max(rc) if rc else None,"gazebo_clock_gap_max_ms":max(gc) if gc else None,"matched_scan_timestamps":len(matched),"ros_minus_gazebo_scan_receipt_lag_median_ms":statistics.median([x/1e6 for x in matched]) if matched else None,"ros_minus_gazebo_scan_receipt_lag_max_ms":max(matched)/1e6 if matched else None,"cmd_vel_publisher_count_min":min(pubcounts) if pubcounts else None,"cmd_vel_publisher_count_max":max(pubcounts) if pubcounts else None,"cmd_vel_publisher_nodes":sorted(set(x["node"] for x in owners)),"cmd_vel_policy_publisher_count_max":max((r["cmd_vel_policy_publisher_count"] for r in graph),default=None),"cmd_vel_subscriber_count_max":max((r["cmd_vel_subscriber_count"] for r in graph),default=None),"final_command_count_observed":len(final_cmds),"nonzero_final_command_count":sum(1 for _,x,z in final_cmds if x!=0 or z!=0),"max_abs_odom_linear_mps":max((abs(r[3]) for r in odom),default=None),"max_abs_odom_angular_radps":max((abs(r[4]) for r in odom),default=None),"watchdog_status_samples":len(watchdog),"launch_stop":launch_stop,"supervisor_stop":supervisor_stop,"artifacts":["probe.py","launch.log","supervisor.log","scan_ros.csv","scan_gazebo.csv","clock_ros.csv","clock_gazebo.csv","odom.csv","watchdog_status.csv","final_cmd_zero.csv","ros_endpoints.jsonl"]}
with open(OUT/"summary.json","x") as f: json.dump(summary,f,indent=2); f.write("\n")
