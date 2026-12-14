from pathlib import Path
import ctypes,json,hashlib,sys
lib=ctypes.PyDLL('/home/nvviet05/robot_aplus_ws/audit_sandbox/libaplus_gil_identity.so')
field=lib.aplus_gil_field;field.argtypes=[ctypes.c_int];field.restype=ctypes.c_size_t
result={name:field(i) for i,name in enumerate(['gil','cond','mutex','switch_cond','switch_mutex'])}
result['interpreter']=sys.executable;result['binary_sha256']=hashlib.sha256(Path(sys.executable).read_bytes()).hexdigest()
result['observed_wait_mutex']=11838088;result['match']=result['mutex']==result['observed_wait_mutex']
print(json.dumps(result,indent=2));assert result['match']
