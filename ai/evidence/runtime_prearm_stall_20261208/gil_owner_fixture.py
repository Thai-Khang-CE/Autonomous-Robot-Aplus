import ctypes,json,os,time,sys,threading
from pathlib import Path
b=Path(sys.argv[1]);lib=ctypes.PyDLL('/home/nvviet05/robot_aplus_ws/audit_sandbox/libaplus_gil_identity_v2.so')
fn=lib.aplus_gil_field;fn.argtypes=[ctypes.c_int];fn.restype=ctypes.c_size_t
identity={'pid':os.getpid(),'boot':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'start_ticks':Path('/proc/self/stat').read_text().rsplit(')',1)[1].split()[19],'fields':{name:fn(i) for i,name in enumerate(['gil','cond','mutex','switch_cond','switch_mutex','last_holder','locked','switch_number','native_id_offset','native_id_size'])}}
(b/'identity.json').write_text(json.dumps(identity))
while not (b/'go').exists():time.sleep(.001)
sys.setswitchinterval(.2)
def hold():
 tid=threading.get_native_id();(b/'holder.json').write_text(json.dumps({'tid':tid,'start_ns':time.monotonic_ns()}));until=time.monotonic()+.15
 while time.monotonic()<until:pass
 (b/'released.json').write_text(json.dumps({'tid':tid,'end_ns':time.monotonic_ns()}))
t=threading.Thread(target=hold);t.start();t.join();time.sleep(.05)
