import ctypes,json
from deadline_probe import Probe
fn=ctypes.CDLL('/home/nvviet05/robot_aplus_ws/audit_sandbox/libaplus_gil_wait_fixture.so').cond_deadline_test;fn.argtypes=[ctypes.c_int];fn.restype=ctypes.c_int
p=Probe();rows=[]
for clock in [0,1]:
 p.begin();rc=fn(clock);p.end();assert rc==110
 sample,=[x for x in p.samples() if x['operation']==2 and not x['gil_mutex']]
 assert sample['clock_id']==clock
 assert 0<sample['deadline_ns']-sample['clock_started_ns']<=30000000
 rows.append(sample)
print(json.dumps({'result':'PASS','glibc_cond_clock_bit_verified':True,'samples':rows},indent=2))
