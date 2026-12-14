"""Bounded ROS-only native publish diagnostic; private topics and zero Twist only."""
import json, mmap, os, struct, sys, time, threading
from pathlib import Path
import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from robot_aplus_rl.diagnostic_ptrace import authorize_optional_ptracer

role, directory = sys.argv[1], Path(sys.argv[2])
if role == "sender": authorize_optional_ptracer()
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
node=rclpy.create_node("isolated_zero_"+role)
boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip()
start=time.monotonic(); records=[]; received=0
from gz.transport13 import Node as GazeboNode
from gz.msgs10.clock_pb2 import Clock as GazeboClock
gz=GazeboNode(); clock_count=0
clock_lock=threading.Lock()
def on_clock(message):
    global clock_count
    stamp=message.sim
    now=time.monotonic()
    valid=stamp.sec>=0 and 0<=stamp.nsec<1_000_000_000
    value=stamp.sec+stamp.nsec/1_000_000_000 if valid else None
    with clock_lock:
        clock_count+=1
if role=="sender":
    assert gz.subscribe(GazeboClock,"/diagnostic/clock",on_clock)
else:
    clock_pub=gz.advertise("/diagnostic/clock",GazeboClock)
    def publish_clock():
        global clock_count
        clock_count+=1
        msg=GazeboClock();msg.sim.sec=clock_count//1000;msg.sim.nsec=(clock_count%1000)*1000000
        clock_pub.publish(msg)
    node.create_timer(.001,publish_clock)
if role == "sender":
    fd=os.open(directory/"publish_state.bin", os.O_RDWR|os.O_CREAT|os.O_EXCL, 0o600)
    os.ftruncate(fd,32); shared=mmap.mmap(fd,32)
    pub=node.create_publisher(Twist,"/diagnostic/zero_cmd",1)
    sequence=0
    def publish():
        global sequence
        sequence+=1
        message=Twist()
        begin=time.monotonic_ns();cpu=time.thread_time_ns()
        struct.pack_into("QQQQ",shared,0,os.getpid(),sequence,begin,0)
        pub.publish(message)
        end=time.monotonic_ns();cpu_end=time.thread_time_ns()
        struct.pack_into("Q",shared,24,end)
        records.append(dict(sequence=sequence,started_ns=begin,finished_ns=end,cpu_ns=cpu_end-cpu,tid=threading.get_native_id(),zero=True))
    node.create_timer(.05,publish)
    # Match the supervisor's immediate zero publish on downstream-stop status.
    node.create_subscription(String,"/diagnostic/downstream_status",lambda _:publish(),10)
else:
    def receive(message):
        global received
        assert all(v==0 for v in (message.linear.x,message.linear.y,message.linear.z,message.angular.x,message.angular.y,message.angular.z))
        received+=1
    node.create_subscription(Twist,"/diagnostic/zero_cmd",receive,10)
    pub=node.create_publisher(String,"/diagnostic/downstream_status",10)
    node.create_timer(.01,lambda:pub.publish(String(data="zero-only diagnostic status")))
try:
    while time.monotonic()-start < 30:
        rclpy.spin_once(node,timeout_sec=.05)
finally:
    if role=="sender": gz.unsubscribe("/diagnostic/clock")
    node.destroy_node();rclpy.try_shutdown()
    (directory/(role+".json")).write_text(json.dumps(dict(pid=os.getpid(),boot_id=boot,received=received,clock_count=clock_count,records=records),indent=2))
    if role=="sender": shared.close();os.close(fd)
