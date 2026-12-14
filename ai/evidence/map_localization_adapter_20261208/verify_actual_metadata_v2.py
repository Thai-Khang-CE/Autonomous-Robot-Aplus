from pathlib import Path
import json,time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from robot_aplus_rl.map_localization import message_publisher_gid
from robot_aplus_rl.command_owner_identity import publisher_gid
base=Path(__file__).resolve().parent
rclpy.init(domain_id=232)
node=Node("localization_metadata_probe")
records=[]
def callback(message,info):records.append((message.data,info))
sub=node.create_subscription(String,"/localization_diagnostics/message_info",callback,1)
pub=node.create_publisher(String,"/localization_diagnostics/message_info",1)
ex=SingleThreadedExecutor();ex.add_node(node)
try:
 deadline=time.monotonic()+5.
 while not records and time.monotonic()<deadline:
  pub.publish(String(data="metadata-probe; no velocity interface"))
  ex.spin_once(timeout_sec=.05)
 assert records,"no DDS metadata received"
 data,info=records[0];actual=message_publisher_gid(info);expected=publisher_gid(pub)
 print("RAW_METADATA",repr(info),"GID_TYPE",type(info.get("publisher_gid")).__name__,"ACTUAL",actual,"EXPECTED",expected,flush=True)
 record={'result':'PASS' if actual==expected else 'FAIL','topic':'/localization_diagnostics/message_info','message_type':'std_msgs/msg/String',
         'metadata_type':type(info).__name__,'metadata':info,'publisher_gid_actual':actual,
         'publisher_gid_expected':expected,'velocity_topics_created':False}
 with (base/'actual_ros_dds_metadata.attempt2.json').open('x') as f:json.dump(record,f,indent=2,default=lambda value:list(value) if isinstance(value,(bytes,bytearray)) else repr(value))
 print(json.dumps(record,indent=2,default=lambda value:list(value) if isinstance(value,(bytes,bytearray)) else repr(value)))
 assert actual==expected and isinstance(info,dict)
finally:
 ex.shutdown(timeout_sec=1.);node.destroy_node();rclpy.shutdown()
