import ctypes
class Sample(ctypes.Structure):
 _fields_=[('started_ns',ctypes.c_uint64),('elapsed_ns',ctypes.c_uint64),('mutex',ctypes.c_void_p),('caller',ctypes.c_void_p),('module',ctypes.c_char_p),('symbol',ctypes.c_char_p),('module_offset',ctypes.c_uint64),('result',ctypes.c_int)]+[(x,ctypes.c_int) for x in ['operation','clock_id','gil_mutex','locked_start','locked_end']]+[(x,ctypes.c_uint64) for x in ['deadline_ns','clock_started_ns','clock_finished_ns','realtime_start_ns','realtime_end_ns','owner_start_tid','owner_end_tid']]
 def data(self):
  row={k:getattr(self,k) for k,_ in self._fields_}
  for k in ['module','symbol']:
   if row[k]:row[k]=row[k].decode(errors='replace')
  return row
class Probe:
 def __init__(self):
  lib=ctypes.PyDLL(None)
  for x in ['configure_gil','begin','end','count','dropped']:
   f=getattr(lib,'aplus_wait_'+x);f.argtypes=[];f.restype=ctypes.c_uint if x in ['count','dropped'] else None;setattr(self,x,f)
  self.read=lib.aplus_wait_read;self.read.argtypes=[ctypes.c_uint,ctypes.POINTER(Sample)];self.read.restype=ctypes.c_int
  self.configure_gil()
 def samples(self):
  rows=[]
  for i in range(self.count()):
   s=Sample();assert self.read(i,ctypes.byref(s))==0;rows.append(s.data())
  return rows
