"""Installed Nav2 zero-only transport fixture, no robot/actuator endpoints."""
import argparse, json, os, signal, subprocess, time
from pathlib import Path

parser=argparse.ArgumentParser()
parser.add_argument("--output",type=Path,required=True)
parser.add_argument("--delay-s",type=float,default=0.0)
parser.add_argument("--source-timeout-s",type=float,default=.3)
parser.add_argument("--expect-stale",action="store_true")
args=parser.parse_args()
assert 0 < args.source_timeout_s <= .3
assert 0 <= args.delay_s <= .2
args.output.mkdir(exist_ok=False)
os.environ["ROS_DOMAIN_ID"]="229"
os.environ["ROS_LOCALHOST_ONLY"]="1"
import rclpy
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from robot_aplus_rl.nav2_command_adapter import nav2_command_rejection_reason

rclpy.init()
node=rclpy.create_node("zero_chain_observer")
sim_ns=100_000_000_000
last_scan_ns=0
boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip()
events=[]; queue=[]; results=[]; children=[]
def record(event,**data):
    events.append(dict(seq=len(events)+1,event=event,monotonic_ns=time.monotonic_ns(),
                       boot_id=boot,observer_sim_ns=sim_ns,**data))
clock=node.create_publisher(Clock,"/clock",10)
scan_pub=node.create_publisher(LaserScan,"/diagnostic/scan",10)
source=node.create_publisher(TwistStamped,"/diagnostic/zero_input",10)
relay=node.create_publisher(TwistStamped,"/diagnostic/monitor_input",10)
def zero(msg):
    return all(getattr(v,k)==0.0 for v in (msg.twist.linear,msg.twist.angular) for k in ("x","y","z"))
def smoothed(msg):
    assert zero(msg)
    stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
    record("smoother_observer_receipt",source_ns=stamp)
    queue.append((time.monotonic()+args.delay_s,msg))
def monitored(msg):
    assert zero(msg)
    stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
    reason=nav2_command_rejection_reason(
        linear_x=0.,linear_y=0.,linear_z=0.,angular_x=0.,angular_y=0.,angular_z=0.,
        frame_id=msg.header.frame_id,source_sim_ns=stamp,current_sim_ns=sim_ns,
        epoch_started_sim_ns=100_000_000_000,clock_received_wall_s=time.monotonic(),
        now_wall_s=time.monotonic(),max_linear_mps=.07,max_angular_radps=.15)
    results.append(dict(source_ns=stamp,age_s=(sim_ns-stamp)/1e9,reason=reason))
    record("monitor_output_adapter_evaluation",**results[-1])
subs=[
 node.create_subscription(TwistStamped,"/diagnostic/smoothed",smoothed,10),
 node.create_subscription(TwistStamped,"/diagnostic/monitor_output",monitored,10)]
params=args.output/"diagnostic_monitor.yaml"
params.write_text("""diagnostic_monitor:
  ros__parameters:
    use_sim_time: true
    enable_stamped_cmd_vel: true
    cmd_vel_in_topic: /diagnostic/monitor_input
    cmd_vel_out_topic: /diagnostic/monitor_output
    base_frame_id: base_footprint
    odom_frame_id: base_footprint
    base_shift_correction: false
    polygons: [StopCircle]
    StopCircle:
      type: circle
      radius: 0.3
      action_type: stop
      min_points: 1
      visualize: false
    observation_sources: [scan]
    scan:
      type: scan
      topic: /diagnostic/scan
      enabled: true
    stop_pub_timeout: 2.0
""")
def launch(exe,name,extra):
    log=(args.output/(name+".log")).open("x")
    p=subprocess.Popen([exe,"--ros-args","-r","__node:="+name,*extra],
        stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    children.append((p,log)); record("process_started",name=name,pid=p.pid)
launch("/opt/ros/jazzy/lib/nav2_velocity_smoother/velocity_smoother","diagnostic_smoother",[
 "-r","cmd_vel:=/diagnostic/zero_input","-r","cmd_vel_smoothed:=/diagnostic/smoothed",
 "-p","use_sim_time:=true","-p","enable_stamped_cmd_vel:=true",
 "-p","stamp_smoothed_velocity_with_smoothing_time:=false",
 "-p",f"velocity_timeout:={args.source_timeout_s}","-p","smoothing_frequency:=20.0"])
launch("/opt/ros/jazzy/lib/nav2_collision_monitor/collision_monitor","diagnostic_monitor",[
 "--params-file",str(params)])
clients={n:node.create_client(ChangeState,"/"+n+"/change_state")
         for n in ("diagnostic_monitor","diagnostic_smoother")}
def pump(duration):
    global sim_ns, last_scan_ns
    end=time.monotonic()+duration; last=time.monotonic()
    while time.monotonic()<end:
        now=time.monotonic();sim_ns+=int((now-last)*1e9);last=now
        msg=Clock();msg.clock.sec,msg.clock.nanosec=divmod(sim_ns,10**9)
        clock.publish(msg)
        if sim_ns-last_scan_ns>=20_000_000:
            scan=LaserScan();scan.header.stamp=msg.clock;scan.header.frame_id="base_footprint"
            scan.angle_min=-1.;scan.angle_max=1.;scan.angle_increment=.1
            scan.range_min=.05;scan.range_max=10.;scan.ranges=[5.]*21
            scan_pub.publish(scan);last_scan_ns=sim_ns
        while queue and queue[0][0]<=now:
            _,message=queue.pop(0)
            record("relay_publish_call",source_ns=message.header.stamp.sec*10**9+message.header.stamp.nanosec)
            relay.publish(message);record("relay_publish_return")
        rclpy.spin_once(node,timeout_sec=.003)
def transition(name,state):
    c=clients[name];deadline=time.monotonic()+4
    while not c.wait_for_service(timeout_sec=.05):
        pump(.01)
        if time.monotonic()>deadline:raise RuntimeError("missing lifecycle service: "+name)
    q=ChangeState.Request();q.transition.id=state;f=c.call_async(q)
    while not f.done() and time.monotonic()<deadline:pump(.01)
    if not f.done() or not f.result().success:raise RuntimeError("lifecycle rejected: "+name)
    record("lifecycle_transition",name=name,transition=state)
try:
    pump(.3)
    for name in clients:
        transition(name,Transition.TRANSITION_CONFIGURE)
        transition(name,Transition.TRANSITION_ACTIVATE)
    deadline=time.monotonic()+3
    while source.get_subscription_count()!=1 or relay.get_subscription_count()!=1:
        pump(.01)
        if time.monotonic()>deadline: raise RuntimeError("DDS endpoints not ready")
    pump(.3)
    msg=TwistStamped();msg.header.frame_id="base_footprint"
    stamp=sim_ns;msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(stamp,10**9)
    record("source_zero_publish_call",source_ns=stamp);source.publish(msg);record("source_zero_publish_return")
    pump(.9)
    assert len(results)>=2,results
    assert all(r["source_ns"]==stamp for r in results),results
    counts={k:sum(r["reason"]==k for r in results) for k in (None,"source_command_stale")}
    assert sum(counts.values())==len(results),results
    if args.expect_stale: assert counts["source_command_stale"]>0,results
    else: assert counts["source_command_stale"]==0,results
    summary=dict(result="PASS",zero_only=True,delay_injection_s=args.delay_s,
       source_timeout_s=args.source_timeout_s,expect_stale=args.expect_stale,
       received_count=len(results),accepted_count=counts[None],
       stale_rejected_count=counts["source_command_stale"],max_source_age_s=max(r["age_s"] for r in results),
       scope="synthetic-scan diagnostic header/transport fixture; not production safety qualification",
       exact_per_message_matching=False)
    for name in clients:
        transition(name,Transition.TRANSITION_DEACTIVATE)
        transition(name,Transition.TRANSITION_CLEANUP)
except Exception as exc:summary=dict(result="FAIL",reason=repr(exc))
finally:
    exits=[]
    for p,log in reversed(children):
        if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        try:rc=p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid,signal.SIGTERM);rc=p.wait(timeout=3)
        exits.append(dict(pid=p.pid,returncode=rc));log.close()
    summary["process_exits"]=exits
    (args.output/"events.jsonl").write_text("".join(json.dumps(x)+"\n" for x in events))
    (args.output/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    node.destroy_node();rclpy.shutdown()
print(json.dumps(summary,indent=2))
if summary["result"]!="PASS" or any(x["returncode"]!=0 for x in exits):raise SystemExit(1)
