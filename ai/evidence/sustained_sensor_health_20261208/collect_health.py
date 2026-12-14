from pathlib import Path
import json,os,queue,signal,sys,threading,time
from gz.transport13 import Node
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.msgs10.laserscan_pb2 import LaserScan
BASE=Path(sys.argv[1]);OUT=Path(sys.argv[2]);STOP=Path(sys.argv[3])
boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
rows=queue.Queue(maxsize=8192);dropped=0;done=threading.Event()
signal.signal(signal.SIGINT,lambda *_:done.set())

def enqueue(event,**fields):
 global dropped
 try:rows.put_nowait({'event':event,'clock':'CLOCK_MONOTONIC','monotonic_ns':time.monotonic_ns(),'raw_ns':time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW),'boot_id':boot,'pid':os.getpid(),**fields})
 except queue.Full:dropped+=1

def stats(msg):
 enqueue('world_statistics',real_time_factor=msg.real_time_factor,
  sim_time_s=msg.sim_time.sec+msg.sim_time.nsec/1e9,
  real_time_s=msg.real_time.sec+msg.real_time.nsec/1e9,
  paused=msg.paused,iterations=msg.iterations)

def scan(msg):
 enqueue('native_scan_observed',scan_sim_s=msg.header.stamp.sec+msg.header.stamp.nsec/1e9,ray_count=len(msg.ranges))

def read(path):
 try:return Path(path).read_text().strip()
 except (OSError,ProcessLookupError):return None
node=Node()
assert node.subscribe(WorldStatistics,'/world/aplus/stats',stats)
assert node.subscribe(LaserScan,'/lidar',scan)
start=time.clock_gettime(time.CLOCK_MONOTONIC_RAW);cpu_start=time.process_time()
with OUT.open('x') as output:
 while not done.is_set() and not STOP.exists() and time.clock_gettime(time.CLOCK_MONOTONIC_RAW)-start<240:
  identity=BASE/'loaded_plugin_identity.json';pid=None
  if identity.exists():
   try:pid=json.loads(identity.read_text())['process_identity']['pid']
   except (OSError,KeyError,json.JSONDecodeError):pass
  enqueue('resource_sample',cpu_stat=read('/proc/stat').splitlines()[0],
   loadavg=read('/proc/loadavg'),meminfo=read('/proc/meminfo'),
   pressure={k:read('/proc/pressure/'+k) for k in ('cpu','memory','io')},
   server_pid=pid,server_stat=read(f'/proc/{pid}/stat') if pid else None,
   server_status=read(f'/proc/{pid}/status') if pid else None,
   server_io=read(f'/proc/{pid}/io') if pid else None,
   server_schedstat=read(f'/proc/{pid}/schedstat') if pid else None)
  while True:
   try:r=rows.get_nowait()
   except queue.Empty:break
   output.write(json.dumps(r)+'\n')
  output.flush();done.wait(.5)
 node.unsubscribe('/world/aplus/stats');node.unsubscribe('/lidar')
 while not rows.empty():output.write(json.dumps(rows.get_nowait())+'\n')
 output.flush()
summary={'dropped':dropped,'clock':'CLOCK_MONOTONIC','boot_id':boot,'wall_raw_s':time.clock_gettime(time.CLOCK_MONOTONIC_RAW)-start,'process_cpu_s':time.process_time()-cpu_start,'intent':'read-only resource/statistics collector; no ROS or Gazebo command publisher'}
with OUT.with_suffix('.summary.json').open('x') as f:json.dump(summary,f,indent=2)
