"""Diagnostic only: actual supervisor, synthetic transport, no arm clients/controller."""
import json,mmap,os,struct,sys,time
from pathlib import Path
role,directory=sys.argv[1],Path(sys.argv[2])
if role=="sender":
    from rclpy.publisher import Publisher
    fd=os.open(directory/"publish_state.bin",os.O_RDWR|os.O_CREAT|os.O_EXCL,0o600)
    os.ftruncate(fd,32);shared=mmap.mmap(fd,32)
    original=Publisher.publish
    sequence=0;records=[]
    def observed_publish(self,message):
        global sequence
        if self.topic_name!="/cmd_vel":return original(self,message)
        assert all(x==0 for x in (message.linear.x,message.linear.y,message.linear.z,message.angular.x,message.angular.y,message.angular.z)), "diagnostic forbids nonzero command"
        sequence+=1;begin=time.monotonic_ns();cpu=time.thread_time_ns()
        struct.pack_into("QQQQ",shared,0,os.getpid(),sequence,begin,0)
        original(self,message)
        end=time.monotonic_ns();cpu_end=time.thread_time_ns()
        struct.pack_into("Q",shared,24,end)
        records.append(dict(sequence=sequence,started_ns=begin,finished_ns=end,cpu_ns=cpu_end-cpu,zero=True))
    Publisher.publish=observed_publish
    os.environ["ROBOT_APLUS_TRACE_PATH"]=str(directory/"supervisor.jsonl")
    os.environ["ROBOT_APLUS_TRACE_MODE"]="expanded"
    from robot_aplus_rl.ros_command_supervisor import main
    try:main()
    finally:
        (directory/"sender.json").write_text(json.dumps(dict(pid=os.getpid(),records=records),indent=2))
        shared.close();os.close(fd)
else:
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String
    from gz.transport13 import Node as GazeboNode
    from gz.msgs10.clock_pb2 import Clock
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node("synthetic_disarmed_feedback")
    received=0;clock_count=0
    def receive(message):
        global received
        assert all(x==0 for x in (message.linear.x,message.linear.y,message.linear.z,message.angular.x,message.angular.y,message.angular.z))
        received+=1
    node.create_subscription(Twist,"/cmd_vel",receive,10)
    pub=node.create_publisher(String,"/model/robot_aplus/command_watchdog/status",10)
    # Synthetic expired status always blocks downstream authorization.
    node.create_timer(.01,lambda:pub.publish(String(data=f"expired wheel_targets_zero=true wall={time.monotonic():.9f} epoch=0")))
    gz=GazeboNode();clock_pub=gz.advertise("/world/aplus/clock",Clock)
    def clock():
        global clock_count
        clock_count+=1;message=Clock();message.sim.sec=clock_count//1000;message.sim.nsec=(clock_count%1000)*1000000
        clock_pub.publish(message)
    node.create_timer(.001,clock)
    start=time.monotonic()
    try:
        while time.monotonic()-start<30:rclpy.spin_once(node,timeout_sec=.05)
    finally:
        node.destroy_node();rclpy.try_shutdown()
        (directory/"receiver.json").write_text(json.dumps(dict(received=received,clock_count=clock_count)))
