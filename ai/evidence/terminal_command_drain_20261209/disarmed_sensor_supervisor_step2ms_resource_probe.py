#!/usr/bin/env python3
"""One disarmed sensor/resource isolation probe; not a preflight qualification."""
import os,sys,json,time,csv,subprocess,threading,resource
from pathlib import Path
import yaml,rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped
from ament_index_python.packages import get_package_share_directory
from verify_policy_navigation import supervisor_command
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from verify_stage_c_world_readiness import _stop_process_group
root=Path.cwd()
out=Path(sys.argv[1]).resolve()
out.mkdir(parents=True,exist_ok=False)
boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip()
domain=str(120+os.getpid()%60)
partition="aplus_disarmed_sensor_resources_"+str(os.getpid())
os.environ.update(ROS_DOMAIN_ID=domain,GZ_PARTITION=partition,
                  ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                  ROBOT_APLUS_GZ_TRACE_PATH=str(out/"watchdog.jsonl"),
                  ROBOT_APLUS_LIFECYCLE_TRACE_PATH=str(out/"watchdog_lifecycle.jsonl"))
for name in ["ROS_STATIC_PEERS","FASTRTPS_DEFAULT_PROFILES_FILE","FASTDDS_DEFAULT_PROFILES_FILE",
             "FASTDDS_ENVIRONMENT_FILE","SKIP_DEFAULT_XML"]:
    os.environ.pop(name,None)
manifest=yaml.safe_load(Path("ai/evidence/terminal_command_drain_20261209/scenario_manifest_physics2ms_validation.yaml").read_text())
scenario=next(s for s in manifest["scenarios"] if s["scenario_id"]=="open-validation-00-06")
command=["ros2","launch","robot_aplus_simulation","simulation.launch.py",
         "world:="+str(Path(scenario["world_file"]).with_suffix("")).removeprefix("worlds/"),
         "gui:=false","spawn_robot:=true","benchmark_navigation:=true",
         "qualification_scan_hz:=30","isolated_scan_bridge:=true","isolated_command_bridge:=true",
         *["start_"+key+":="+str(scenario["start_pose"][key]) for key in ["x","y","yaw"]]]
events=[]; lock=threading.Lock()
def record(event,**fields):
    row=dict(clock="CLOCK_MONOTONIC",monotonic_ns=time.monotonic_ns(),
             thread_cpu_ns=time.thread_time_ns(),pid=os.getpid(),tid=threading.get_native_id(),
             boot_id=boot,event=event,**fields)
    with lock:events.append(row)
rclpy.init()
class Observer(Node):
    def __init__(self):
        super().__init__("disarmed_sensor_resource_observer")
        self.last_scan=self.last_clock=None
        self.count=0;self.fault=None;self.latest_sim_ns=None
        self.goal_pub=self.create_publisher(PoseStamped,"/policy_safety/goal_pose",1)
        self.create_subscription(Clock,"/clock",self.clock,10)
        self.create_subscription(LaserScan,"/scan",self.scan,10)
        self.create_subscription(Twist,"/cmd_vel",self.cmd,10)
        self.create_subscription(Odometry,"/odom",self.odom,10)
        self.create_subscription(String,"/model/robot_aplus/command_watchdog/status",self.status,10)
    def clock(self,msg):
        self.last_clock=time.monotonic()
        self.latest_sim_ns=msg.clock.sec*10**9+msg.clock.nanosec
        record("ros_clock",sim_ns=self.latest_sim_ns)
    def scan(self,msg):
        self.last_scan=time.monotonic();self.count+=1
        record("ros_scan",sim_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec)
    def cmd(self,msg):
        nonzero=any(getattr(v,k)!=0 for v in [msg.linear,msg.angular] for k in ["x","y","z"])
        record("unexpected_final_command",nonzero=nonzero)
        if nonzero:self.fault="unexpected_nonzero_final_command"
    def odom(self,msg):
        if abs(msg.twist.twist.linear.x)>.003 or abs(msg.twist.twist.angular.z)>.005:
            self.fault="unexpected_odometry_motion"
    def status(self,msg):
        record("watchdog_status",status=msg.data)
        fields=dict(x.split("=",1) for x in msg.data.split() if "=" in x)
        identity=out/"loaded_plugin_identity.json"
        if not identity.exists() and fields.get("boot")==boot and fields.get("pid","").isdigit():
            with identity.open("x") as f:
                json.dump(dict(process_identity=dict(pid=int(fields["pid"]),boot=boot)),f)
        if "wheel_targets_zero=false" in msg.data:self.fault="nonzero_wheel_target"
        if msg.data.split()[0] == "leased":self.fault="unexpected_native_arm_authorization"
node=Observer()
record("diagnostic_configuration",command=command,ros_domain_id=domain,gz_partition=partition,
       omitted_components=["Nav2","policy","candidate publisher"],arm_operations=0,
       added_component="real supervisor disarmed with goal data and zero-only interlock",
       observation_scope="minimal disarmed sensor profile; not nominal Nav2 equivalence",
       reused_native_collector="ai/evidence/sustained_sensor_health_20261208/collect_health.py")
start=time.monotonic();ready=None;last_resource=0;last_goal=0
supervisor=None;supervisor_log=None
proc=None;collector=None;result="INCOMPLETE";reason=None
try:
    with (out/"launch.log").open("x") as log,(out/"events.jsonl").open("x") as stream:
        proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        record("launch_started",launch_pid=proc.pid)
        collector=subprocess.Popen([sys.executable,
            "ai/evidence/sustained_sensor_health_20261208/collect_health.py",str(out),
            str(out/"native_health.jsonl"),str(out/"collector.stop")],
            stdout=log,stderr=subprocess.STDOUT)
        while time.monotonic()-start<80:
            rclpy.spin_once(node,timeout_sec=.01)
            now=time.monotonic()
            if proc.poll() is not None:raise RuntimeError("simulation launch exited")
            if node.fault:raise RuntimeError(node.fault)
            if supervisor is None and node.count>=30:
                sup_env=os.environ.copy()
                sup_env.update(ROBOT_APLUS_REQUIRE_SIMULATION_STOP="1",
                    ROBOT_APLUS_TRACE_PATH=str(out/"supervisor.jsonl"),
                    ROBOT_APLUS_OWNER_IDENTITY=str(out/"supervisor_identity.json"))
                profile=Path(get_package_share_directory("robot_aplus_simulation"))/"config/supervisor_fastdds_loopback.xml"
                supervisor_log=(out/"supervisor.log").open("x")
                supervisor=subprocess.Popen(supervisor_command(profile,
                    safety_goal_topic="/policy_safety/goal_pose",safety_goal_tolerance_m=.25,
                    laser_inf_is_no_return=True),env=sup_env,stdout=supervisor_log,
                    stderr=subprocess.STDOUT,start_new_session=True)
                record("supervisor_started",supervisor_pid=supervisor.pid,explicit_arm_requests=0)
            if supervisor is not None and supervisor.poll() is not None:
                raise RuntimeError("supervisor exited during disarmed diagnostic")
            if node.latest_sim_ns is not None and now-last_goal>=.1:
                last_goal=now
                goal=PoseStamped()
                goal.header.frame_id="odom"
                goal.header.stamp.sec,goal.header.stamp.nanosec=divmod(node.latest_sim_ns,10**9)
                goal.pose.position.x=6.161169
                goal.pose.orientation.w=1.
                node.goal_pub.publish(goal)
            if ready is None and node.count>=60 and supervisor is not None and node.count_publishers("/cmd_vel")==1 and node.last_clock and now-node.last_clock<.1:
                ready=now;record("disarmed_measurement_started")
            if ready is not None and (now-node.last_scan>.3 or now-node.last_clock>.3):
                raise RuntimeError("disarmed_sensor_or_clock_gap_exceeded300ms")
            if now-last_resource>=1:
                last_resource=now
                record("resource_sample",utc_ns=time.time_ns(),loadavg=os.getloadavg(),
                       proc_stat=Path("/proc/stat").read_text().splitlines()[0],
                       meminfo=Path("/proc/meminfo").read_text().splitlines()[:6],
                       observer_rusage=list(resource.getrusage(resource.RUSAGE_SELF)),
                       supervisor_stat=(Path(f"/proc/{supervisor.pid}/stat").read_text() if supervisor else None),
                       supervisor_schedstat=(Path(f"/proc/{supervisor.pid}/schedstat").read_text() if supervisor else None))
                if node.count_publishers("/cmd_vel")>1:raise RuntimeError("unexpected_duplicate_final_owner")
            with lock:
                batch=events[:];events.clear()
            for row in batch:stream.write(json.dumps(row,separators=(",",":"))+"\n")
            stream.flush()
            if ready is not None and now-ready>=45:
                result="OBSERVED_WITHOUT_SENSOR_GAP";break
        else:raise RuntimeError("sensor_startup_or_duration_limit")
except Exception as e:
    result="DIAGNOSTIC_ABORT";reason=repr(e)
    record("diagnostic_abort",reason=reason)
finally:
    if supervisor is not None:
        _stop_process_group(supervisor,out/"supervisor.cleanup.json")
        supervisor_log.close()
    if collector is not None:
        (out/"collector.stop").touch(exist_ok=False)
        try:collector.wait(timeout=4)
        except subprocess.TimeoutExpired:
            collector.send_signal(2);collector.wait(timeout=3)
    if proc is not None:_stop_process_group(proc,out/"simulation.cleanup.json")
    with (out/"events.jsonl").open("a") as stream:
        with lock:batch=events[:];events.clear()
        for row in batch:stream.write(json.dumps(row,separators=(",",":"))+"\n")
    node.destroy_node();rclpy.shutdown()
    summary=dict(result=result,reason=reason,duration_wall_s=time.monotonic()-start,
                 boot_id=boot,ros_domain_id=domain,gz_partition=partition,
                 qualification_result="NOT_APPLICABLE_DISARMED_DIAGNOSTIC",
                 ros_scan_count=node.count,command=command)
    (out/"summary.json").write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary))
if reason:raise SystemExit(1)
