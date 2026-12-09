import json, time, os, traceback
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from gz.transport13 import Node as GazeboNode
class DiagnosticExecutor(SingleThreadedExecutor):
    def _take_subscription(self, sub):
        try:
            return super()._take_subscription(sub)
        except BaseException:
            print(json.dumps(dict(event='take_exception', topic=sub.topic_name, message_type=str(sub.msg_type), mono=time.monotonic(), pid=os.getpid())), flush=True)
            raise
rclpy.init()
node=rclpy.create_node('isolated_subscription_fixture')
executor=DiagnosticExecutor()
executor.add_node(node)
gazebo=GazeboNode()
counts={}
try:
    for cls in (PoseStamped,LaserScan,Odometry,Clock,String,TFMessage):
        counts[cls.__name__]=0
        topic='/diagnostic/'+cls.__name__.lower()
        def callback(msg, key=cls.__name__): counts[key]+=1
        sub=node.create_subscription(cls,topic,callback,10)
        pub=node.create_publisher(cls,topic,10)
        deadline=time.monotonic()+4
        while time.monotonic()<deadline and counts[cls.__name__]<50:
            message=cls()
            if cls is LaserScan:
                message.ranges=[float('inf'),float('nan'),0.1,1.1]
            pub.publish(message)
            executor.spin_once(timeout_sec=0.02)
        print(json.dumps(dict(type=cls.__name__,received=counts[cls.__name__])),flush=True)
        assert counts[cls.__name__]>=50
        node.destroy_subscription(sub)
        node.destroy_publisher(pub)
finally:
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
