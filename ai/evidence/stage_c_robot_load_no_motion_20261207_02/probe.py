import csv,json,os,signal,subprocess,time,statistics
from pathlib import Path
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from gz.msgs10.laserscan_pb2 import LaserScan as GzLaserScan
from gz.msgs10.clock_pb2 import Clock as GzClock
from gz.transport13 import Node as GzNode
OUT=Path(__file__).resolve().parent
ENV=os.environ.copy()
ENV["ROS_DOMAIN_ID"]="223"
ENV["ROS_AUTOMATIC_DISCOVERY_RANGE"]="LOCALHOST"
ENV["GZ_PARTITION"]="robot_aplus_robot_load_no_motion_20261207_02"
ENV["RMW_IMPLEMENTATION"]="rmw_fastrtps_cpp"
os.environ.update(ENV)
scan_ros=[]; scan_gz=[]; clock_ros=[]; clock_gz=[]; odom=[]; watchdog=[]
class Observer(Node):
 def __init__(self):
  super().__init__("robot_load_no_motion_observer")
  self.create_subscription(LaserScan,"/scan",self.on_scan,10)
  self.create_subscription(RosClock,"/clock",self.on_clock,10)
  self.create_subscription(Odometry,"/odom",self.on_odom,10)
  self.create_subscription(String,"/model/robot_aplus/command_watchdog/status",self.on_status,10)
 def on_scan(self,m):
  scan_ros.append((time.monotonic_ns(),int(m.header.stamp.sec)*1000000000+int(m.header.stamp.nanosec),len(m.ranges)))
 def on_clock(self,m):
  clock_ros.append((time.monotonic_ns(),int(m.clock.sec)*1000000000+int(m.clock.nanosec)))
 def on_odom(self,m):
  odom.append((time.monotonic_ns(),m.pose.pose.position.x,m.pose.pose.position.y,m.twist.twist.linear.x,m.twist.twist.angular.z))
 def on_status(self,m):
  watchdog.append((time.monotonic_ns(),m.data))
def gaps(values): return [(b[0]-a[0])/1e6 for a,b in zip(values,values[1:])]
launch_log=open(OUT/"launch.log","wb")
launch=subprocess.Popen(["ros2","launch","robot_aplus_simulation","simulation.launch.py","world:=motion_safety_fixture","gui:=false","spawn_robot:=true","isolated_scan_bridge:=true","isolated_command_bridge:=true"],env=ENV,stdout=launch_log,stderr=subprocess.STDOUT,start_new_session=True)
launch_pgid=launch.pid
rclpy.init(); observer=Observer(); gz_node=GzNode()
def on_gz_scan(m):
 s=m.header.stamp; scan_gz.append((time.monotonic_ns(),int(s.sec)*1000000000+int(s.nsec),int(m.count)))
def on_gz_clock(m):
 clock_gz.append((time.monotonic_ns(),int(m.sim.sec)*1000000000+int(m.sim.nsec)))
assert gz_node.subscribe(GzLaserScan,"/lidar",on_gz_scan)
assert gz_node.subscribe(GzClock,"/world/aplus/clock",on_gz_clock)
graph=[]
def graph_sample():
 pubs=observer.get_publishers_info_by_topic("/cmd_vel")
 policy=observer.get_publishers_info_by_topic("/cmd_vel_policy")
 subs=observer.get_subscriptions_info_by_topic("/cmd_vel")
 graph.append({"monotonic_ns":time.monotonic_ns(),"cmd_vel_publisher_count":len(pubs),"cmd_vel_publishers":[{"node":p.node_name,"namespace":p.node_namespace,"gid":bytes(p.endpoint_gid).hex()} for p in pubs],"cmd_vel_subscriber_count":len(subs),"cmd_vel_policy_publisher_count":len(policy)})
started=time.monotonic(); launch_returncode=None; exception=None
try:
 deadline=started+15.0; next_graph=started
 while time.monotonic()<deadline and not scan_ros:
  if launch.poll() is not None: break
  rclpy.spin_once(observer,timeout_sec=.05)
  if time.monotonic()>=next_graph: graph_sample(); next_graph=time.monotonic()+.25
 if graph and graph[-1]["cmd_vel_publisher_count"]!=0:
  raise RuntimeError("unexpected ROS /cmd_vel publisher")
 if scan_ros:
  deadline=time.monotonic()+7.0
  while time.monotonic()<deadline and launch.poll() is None:
   rclpy.spin_once(observer,timeout_sec=.05)
   if time.monotonic()>=next_graph: graph_sample(); next_graph=time.monotonic()+.25
 graph_sample()
except BaseException as exc:
 exception=repr(exc)
finally:
 try: gz_node.unsubscribe("/lidar"); gz_node.unsubscribe("/world/aplus/clock")
 except Exception: pass
 try: observer.destroy_node()
 except Exception: pass
 try: rclpy.shutdown()
 except Exception: pass
 try:
  os.killpg(launch_pgid,signal.SIGINT)
 except ProcessLookupError: pass
 try: launch_returncode=launch.wait(timeout=6)
 except subprocess.TimeoutExpired:
  try: os.killpg(launch_pgid,signal.SIGTERM)
  except ProcessLookupError: pass
  try: launch_returncode=launch.wait(timeout=2)
  except subprocess.TimeoutExpired:
   try: os.killpg(launch_pgid,signal.SIGKILL)
   except ProcessLookupError: pass
   launch_returncode=launch.wait(timeout=2)
 time.sleep(.2)
 try:
  os.killpg(launch_pgid,0)
  group_still_alive=True
  os.killpg(launch_pgid,signal.SIGKILL)
 except ProcessLookupError: group_still_alive=False
 launch_log.close()
for filename,headers,rows in [
 ("scan_ros.csv",["receipt_monotonic_ns","scan_sim_time_ns","ray_count"],scan_ros),
 ("scan_gazebo.csv",["receipt_monotonic_ns","scan_sim_time_ns","ray_count"],scan_gz),
 ("clock_ros.csv",["receipt_monotonic_ns","sim_time_ns"],clock_ros),
 ("clock_gazebo.csv",["receipt_monotonic_ns","sim_time_ns"],clock_gz),
 ("odom.csv",["receipt_monotonic_ns","x","y","linear_x","angular_z"],odom),
 ("watchdog_status.csv",["receipt_monotonic_ns","status"],watchdog)]:
 with open(OUT/filename,"x",newline="") as f:
  w=csv.writer(f); w.writerow(headers); w.writerows(rows)
with open(OUT/"ros_endpoints.jsonl","x") as f:
 for row in graph: f.write(json.dumps(row,separators=(",",":"))+"\n")
gz_by_stamp={}
for row in scan_gz: gz_by_stamp.setdefault(row[1],[]).append(row)
matched=[]
for row in scan_ros:
 candidates=gz_by_stamp.get(row[1],[])
 if len(candidates)==1: matched.append((row[1],row[0]-candidates[0][0]))
rg=gaps(scan_ros); gg=gaps(scan_gz); cr=gaps(clock_ros); cg=gaps(clock_gz)
pubcounts=[r["cmd_vel_publisher_count"] for r in graph]
result="PASS" if len(scan_ros)>=20 and len(scan_gz)>=20 and pubcounts and max(pubcounts)==0 and not group_still_alive and exception is None else "INCOMPLETE"
summary={"result":result,"phase":"robot + ROS/Gazebo bridges no-motion; supervisor and worker absent; no arm/service call","ros_domain_id":223,"gz_partition":ENV["GZ_PARTITION"],"rmw":ENV["RMW_IMPLEMENTATION"],"boot_id":Path("/proc/sys/kernel/random/boot_id").read_text().strip(),"launch_pid":launch.pid,"launch_returncode":launch_returncode,"launch_process_group_remains":group_still_alive,"exception":exception,"scan_ros_count":len(scan_ros),"scan_gazebo_count":len(scan_gz),"ros_scan_gap_max_ms":max(rg) if rg else None,"ros_scan_gap_median_ms":statistics.median(rg) if rg else None,"gazebo_scan_gap_max_ms":max(gg) if gg else None,"gazebo_scan_gap_median_ms":statistics.median(gg) if gg else None,"ros_clock_gap_max_ms":max(cr) if cr else None,"gazebo_clock_gap_max_ms":max(cg) if cg else None,"ros_to_gazebo_matched_scan_count":len(matched),"ros_minus_gazebo_scan_receipt_lag_median_ms":statistics.median([v/1e6 for _,v in matched]) if matched else None,"ros_minus_gazebo_scan_receipt_lag_max_ms":max(v for _,v in matched)/1e6 if matched else None,"ros_cmd_vel_publisher_count_max":max(pubcounts) if pubcounts else None,"ros_cmd_vel_publisher_count_min":min(pubcounts) if pubcounts else None,"watchdog_status_samples":len(watchdog),"odom_samples":len(odom),"max_abs_odom_linear_mps":max((abs(r[3]) for r in odom),default=None),"max_abs_odom_angular_radps":max((abs(r[4]) for r in odom),default=None),"graph_samples":len(graph),"nonzero_command_publication":"none; no ROS /cmd_vel publisher was observed","artifacts":["probe.py","launch.log","scan_ros.csv","scan_gazebo.csv","clock_ros.csv","clock_gazebo.csv","odom.csv","watchdog_status.csv","ros_endpoints.jsonl"]}
with open(OUT/"summary.json","x") as f: json.dump(summary,f,indent=2); f.write("\n")
