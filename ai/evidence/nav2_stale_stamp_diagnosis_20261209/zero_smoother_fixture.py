"""Zero-only installed Nav2 smoother stamp/timeout diagnostic; no actuator topics."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ["ROS_DOMAIN_ID"] = "231"
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import rclpy
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock

OUT = Path(__file__).resolve().parent
records = []
def record(event, **data):
    records.append(dict(event=event, monotonic_ns=time.monotonic_ns(),
                        boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(), **data))

rclpy.init()
node = rclpy.create_node("nav2_stamp_contract_observer")
clock = node.create_publisher(Clock, "/clock", 10)
pub = node.create_publisher(TwistStamped, "/diagnostic/zero_input", 10)
sim_ns = 100_000_000_000
outputs = []
def receive(msg):
    row = dict(source_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
               observer_sim_ns=sim_ns, linear=msg.twist.linear.x,
               angular=msg.twist.angular.z)
    outputs.append(row)
    record("smoother_output", **row)
sub = node.create_subscription(TwistStamped, "/diagnostic/zero_output", receive, 10)
client = node.create_client(ChangeState, "/diagnostic_smoother/change_state")
log = (OUT/"smoother_process.log").open("x")
process = subprocess.Popen([
    "/opt/ros/jazzy/lib/nav2_velocity_smoother/velocity_smoother",
    "--ros-args", "-r", "__node:=diagnostic_smoother",
    "-r", "cmd_vel:=/diagnostic/zero_input",
    "-r", "cmd_vel_smoothed:=/diagnostic/zero_output",
    "-p", "use_sim_time:=true", "-p", "enable_stamped_cmd_vel:=true",
    "-p", "stamp_smoothed_velocity_with_smoothing_time:=false",
    "-p", "velocity_timeout:=0.3", "-p", "smoothing_frequency:=20.0"],
    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
record("process_started", pid=process.pid)
def pump(duration):
    global sim_ns
    end=time.monotonic()+duration
    last=time.monotonic()
    while time.monotonic()<end:
        now=time.monotonic()
        sim_ns+=int((now-last)*1e9)
        last=now
        msg=Clock()
        msg.clock.sec,msg.clock.nanosec=divmod(sim_ns,10**9)
        clock.publish(msg)
        rclpy.spin_once(node,timeout_sec=0.005)
def transition(value):
    request=ChangeState.Request()
    request.transition.id=value
    future=client.call_async(request)
    deadline=time.monotonic()+4
    while not future.done() and time.monotonic()<deadline:
        pump(0.01)
    if not future.done() or not future.result().success:
        raise RuntimeError("lifecycle transition failed")
    record("lifecycle_transition", transition=value)
try:
    deadline=time.monotonic()+8
    while not client.wait_for_service(timeout_sec=0.1):
        if time.monotonic()>deadline:
            raise RuntimeError("smoother lifecycle unavailable")
    pump(0.4)
    transition(Transition.TRANSITION_CONFIGURE)
    transition(Transition.TRANSITION_ACTIVATE)
    deadline=time.monotonic()+4
    while pub.get_subscription_count()!=1:
        pump(0.02)
        if time.monotonic()>deadline: raise RuntimeError("input endpoint not discovered")
    pump(0.2)
    assert pub.get_subscription_count()==1
    assert node.count_publishers("/diagnostic/zero_output")==1
    msg=TwistStamped()
    msg.header.frame_id="base_footprint"
    stamp=sim_ns
    msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(stamp,10**9)
    record("zero_input_publish", source_ns=stamp)
    pub.publish(msg)
    pump(0.8)
    assert len(outputs)>=2, outputs
    assert all(x["linear"]==0 and x["angular"]==0 for x in outputs)
    assert all(x["source_ns"]==stamp for x in outputs)
    ages=[(x["observer_sim_ns"]-x["source_ns"])/1e9 for x in outputs]
    summary=dict(result="PASS", scope="zero-only installed smoother stamp preservation and timeout",
                 outputs=len(outputs), source_stamp_preserved=True, zero_only=True,
                 max_observed_source_age_s=max(ages),
                 delayed_consumer_example={"additional_delay_s":0.100,
                   "age_s":ages[-1]+0.100,
                   "above_300ms":ages[-1]+0.100>0.300},
                 limits_unchanged=True, input_topic="/diagnostic/zero_input",
                 output_topic="/diagnostic/zero_output", ros_domain_id=231)
    transition(Transition.TRANSITION_DEACTIVATE)
    transition(Transition.TRANSITION_CLEANUP)
except Exception as exc:
    summary=dict(result="FAIL",reason=repr(exc))
finally:
    os.killpg(process.pid,signal.SIGINT)
    try: rc=process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid,signal.SIGTERM)
        rc=process.wait(timeout=3)
    record("process_exit",returncode=rc)
    summary["process_returncode"]=rc
    (OUT/"events.jsonl").write_text("".join(json.dumps(x)+"\n" for x in records))
    (OUT/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    node.destroy_node()
    rclpy.shutdown()
    log.close()
print(json.dumps(summary,indent=2))
if summary["result"]!="PASS": raise SystemExit(1)
