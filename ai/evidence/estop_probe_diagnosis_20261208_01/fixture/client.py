import json, os, sys, time, threading
from pathlib import Path
from gz.transport13 import Node
from gz.msgs10.boolean_pb2 import Boolean
node=Node(); ticks=[]; heartbeats=[]; done=threading.Event()
def heartbeat():
 while not done.wait(0.005): heartbeats.append(time.monotonic_ns())
thread=threading.Thread(target=heartbeat,daemon=True); thread.start()
subscribed=sys.argv[1]=='subscribed'
if subscribed:
 node.subscribe(Boolean,'/diagnostic/tick',lambda msg: ticks.append(time.monotonic_ns()))
 deadline=time.monotonic()+4
 while len(ticks)<5 and time.monotonic()<deadline: time.sleep(0.01)
 if len(ticks)<5: raise RuntimeError('fixture subscription did not become ready')
else: time.sleep(0.10)
start=time.monotonic_ns(); cpu=time.thread_time_ns()
result,response=node.request('/diagnostic/'+sys.argv[2],Boolean(data=False),Boolean,Boolean,1500)
end=time.monotonic_ns(); cpu_end=time.thread_time_ns()
time.sleep(0.05); done.set(); thread.join(0.2)
print(json.dumps({'mode':sys.argv[1],'service':sys.argv[2],'pid':os.getpid(),'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'clock':'CLOCK_MONOTONIC','started_ns':start,'completed_ns':end,'elapsed_ms':(end-start)/1e6,'thread_cpu_ms':(cpu_end-cpu)/1e6,'python_result':result,'response_data':response.data,'response_hex':response.SerializeToString().hex(),'heartbeat_during_call':sum(start<n<end for n in heartbeats),'max_heartbeat_gap_ms':max([b-a for a,b in zip(heartbeats,heartbeats[1:])] or [0])/1e6,'tick_during_call':sum(start<n<end for n in ticks),'ticks':ticks,'heartbeats':heartbeats}),flush=True)
