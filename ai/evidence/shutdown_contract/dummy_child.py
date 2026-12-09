import json,os,pathlib,signal,sys,time
path=pathlib.Path(os.environ['DUMMY_EVENTS']);mode=os.environ['DUMMY_MODE'];deadline=None
boot=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip()
def record(event,**fields):
 with path.open('a') as f:
  f.write(json.dumps(dict(event=event,pid=os.getpid(),ppid=os.getppid(),pgid=os.getpgrp(),boot_id=boot,monotonic_ns=time.monotonic_ns(),**fields))+'\n');f.flush();os.fsync(f.fileno())
def handle(signum,_):
 global deadline
 record('signal',signal=signal.Signals(signum).name)
 if mode!='ignore' and deadline is None:deadline=time.monotonic()+(1.0 if mode=='delayed' else .1)
signal.signal(signal.SIGINT,handle);signal.signal(signal.SIGTERM,handle)
record('started',mode=mode)
while deadline is None or time.monotonic()<deadline:time.sleep(.01)
if mode!='missing_summary':record('summary',completed=True)
record('exiting',exit_code=0)
