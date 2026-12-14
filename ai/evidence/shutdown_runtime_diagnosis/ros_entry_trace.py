"""Diagnostic bootstrap of the installed ROS CLI; no ROS source is modified."""
import atexit,faulthandler,json,os,pathlib,runpy,signal,sys,threading,time,traceback
output=pathlib.Path(os.environ['ROS_ENTRY_TRACE'])
boot=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip()
stream=output.open('x',encoding='utf-8',buffering=1)
def record(event,**fields):
 stream.write(json.dumps(dict(event=event,monotonic_ns=time.monotonic_ns(),pid=os.getpid(),tid=threading.get_native_id(),boot_id=boot,**fields))+'\n');stream.flush()
def local(frame,event,arg):
 if event=='exception' and issubclass(arg[0],(KeyboardInterrupt,SystemExit,BrokenPipeError)):
  record('exception',type=arg[0].__name__,value=str(arg[1]),file=frame.f_code.co_filename,line=frame.f_lineno,function=frame.f_code.co_name,stack=traceback.format_stack(frame))
 elif event=='return' and frame.f_code.co_name in ('main','run','run_async'):
  record('return',file=frame.f_code.co_filename,function=frame.f_code.co_name,value=repr(arg))
 return local
def trace(frame,event,arg):
 filename=frame.f_code.co_filename
 if event=='call' and any(token in filename for token in ('/ros2cli/cli.py','/launch/launch_service.py','/ros2launch/')):
  frame.f_trace_lines=False
  if frame.f_code.co_name in ('_on_sigint','_on_sigterm','_shutdown','__on_shutdown'):
   event_object=frame.f_locals.get('event')
   record('launch_transition',function=frame.f_code.co_name,reason=str(frame.f_locals.get('reason',getattr(event_object,'reason',''))),due_to_sigint=frame.f_locals.get('due_to_sigint'),signum=frame.f_locals.get('signum'))
  return local
 return None
@atexit.register
def ending():
 record('atexit');os.fsync(stream.fileno())
faulthandler.enable()
faulthandler.register(signal.SIGUSR1,all_threads=True)
record('entry',argv=sys.argv[1:],sid=os.getsid(0),pgid=os.getpgrp())
sys.settrace(trace)
sys.argv=['/opt/ros/jazzy/bin/ros2',*sys.argv[1:]]
try:
 runpy.run_path('/opt/ros/jazzy/bin/ros2',run_name='__main__')
except BaseException as exc:
 record('entry_exception',type=type(exc).__name__,value=str(exc),stack=traceback.format_exc())
 raise
