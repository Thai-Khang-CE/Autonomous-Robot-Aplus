from pathlib import Path
import json,os,signal,time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped,PoseWithCovarianceStamped
from tf2_msgs.msg import TFMessage
from ament_index_python.packages import get_package_prefix
from robot_aplus_rl.localization_monitor import LocalizationInputMonitor,LocalizationMonitorFault
from robot_aplus_rl.command_owner_identity import publisher_gid
from robot_aplus_rl.command_trace import trace_close
base=Path(__file__).resolve().parent
rclpy.init(domain_id=220)
os.environ['ROS_DOMAIN_ID']='220'
node=Node('amcl')
tf=node.create_publisher(TFMessage,'/localization_diagnostics/tf',10)
pose=node.create_publisher(PoseWithCovarianceStamped,'/localization_diagnostics/pose',10)
expected_tf,expected_pose=publisher_gid(tf),publisher_gid(pose)
exe=Path(get_package_prefix('robot_aplus_simulation'))/'lib/robot_aplus_simulation/localization_input_monitor'
probe=None
records=[]
started=time.monotonic_ns()
try:
 probe=LocalizationInputMonitor(exe,extra_arguments=(
  '--ros-args','-r','/tf:=/localization_diagnostics/tf','-r','/amcl_pose:=/localization_diagnostics/pose'))
 deadline=time.monotonic()+5.
 item=TransformStamped();item.header.frame_id='map';item.child_frame_id='odom'
 item.header.stamp.sec=6;item.transform.translation.x=1.;item.transform.translation.y=2.;item.transform.rotation.w=1.
 sample=PoseWithCovarianceStamped();sample.header.frame_id='map';sample.header.stamp.sec=5
 sample.pose.pose.position.x=1.;sample.pose.pose.position.y=2.;sample.pose.pose.orientation.w=1.
 while time.monotonic()<deadline:
  tf.publish(TFMessage(transforms=[item]));pose.publish(sample)
  records.extend(probe.events())
  if sum(r['event']=='map_odom_transform' for r in records)>=5 and sum(r['event']=='amcl_pose' for r in records)>=5:break
  rclpy.spin_once(node,timeout_sec=.02)
 assert sum(r['event']=='map_odom_transform' for r in records)>=5
 assert sum(r['event']=='amcl_pose' for r in records)>=5
 for row in records:
  assert started <= row['monotonic_ns'] <= time.monotonic_ns()
  if row['event']=='map_odom_transform':assert bytes(row['publisher_gid']).hex()==expected_tf
  if row['event']=='amcl_pose':assert bytes(row['publisher_gid']).hex()==expected_pose
 # A stopped read-only monitor must be detected without changing any freshness limit.
 probe.process.send_signal(signal.SIGSTOP)
 deadline=time.monotonic()+.6;fault=None
 while time.monotonic()<deadline:
  try:records.extend(probe.events())
  except LocalizationMonitorFault as error:fault=str(error);break
  time.sleep(.01)
 assert fault=='localization monitor heartbeat stale',fault
 probe.process.send_signal(signal.SIGCONT)
 probe.close();probe=None
 record={'result':'PASS','no_simulation':True,'velocity_publishers_created':False,
  'tf_publisher_gid_expected':expected_tf,'pose_publisher_gid_expected':expected_pose,
  'clock_domain':'CLOCK_MONOTONIC, same boot, native callbacks bracketed by Python clock samples',
  'source_records':records,'expected_monitor_stall_fault':fault,'clean_shutdown':True,
  'installed_rclpy_metadata_GID':'unavailable; actual GID read from rclcpp MessageInfo'}
 with (base/'cpp_monitor_dds_verification.v2.json').open('x') as f:json.dump(record,f,indent=2)
 print(json.dumps({k:v for k,v in record.items() if k!='source_records'},indent=2))
finally:
 if probe is not None:
  if probe.process.poll() is None:probe.process.send_signal(signal.SIGCONT)
  probe.close()
 node.destroy_node();rclpy.shutdown();trace_close()
