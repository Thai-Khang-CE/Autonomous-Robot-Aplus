import ctypes,json,threading,time
from pathlib import Path
from deadline_probe import Probe
lib='/home/nvviet05/robot_aplus_ws/audit_sandbox/libaplus_gil_wait_fixture.so'
busy=ctypes.PyDLL(lib).hold_gil_ms;busy.argtypes=[ctypes.c_uint];busy.restype=None
sleep=ctypes.CDLL(lib).native_sleep_ms;sleep.argtypes=[ctypes.c_uint];sleep.restype=None
p=Probe();ready=threading.Event();go=threading.Event()
def worker():ready.set();go.wait();busy(60)
t=threading.Thread(target=worker);t.start();assert ready.wait(1)
p.begin();go.set();sleep(5);p.end();t.join(1);assert not t.is_alive()
rows=p.samples();gil=[r for r in rows if r['gil_mutex']]
assert gil and not p.dropped();assert any(r['owner_start_tid']==t.native_id and r['locked_start']==1 for r in gil)
assert all(r['operation']==2 and r['deadline_ns']>r['clock_started_ns'] for r in gil)
report={'result':'PASS','worker_tid':t.native_id,'gil_waits':gil,'dropped':p.dropped(),'no_ros_no_motion':True}
print(json.dumps(report,indent=2))
