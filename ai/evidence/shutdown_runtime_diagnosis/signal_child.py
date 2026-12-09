import json,os,pathlib,signal,sys,time
p=pathlib.Path(os.environ['SIGNAL_CHILD_LOG']);mode=os.environ['SIGNAL_CHILD_MODE'];deadline=None
boot=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip()
def record(event,**fields):
 with p.open('a') as file:
  file.write(json.dumps(dict(event=event,monotonic_ns=time.monotonic_ns(),pid=os.getpid(),pgid=os.getpgrp(),boot_id=boot,**fields))+'\n');file.flush()
def handler(signum,_):
 global deadline
 record('handler_entry',signal=signal.Signals(signum).name)
 if deadline is None:deadline=time.monotonic()+.1
if mode=='handled':signal.signal(signal.SIGINT,handler)
elif mode=='default':signal.signal(signal.SIGINT,signal.SIG_DFL)
else:raise ValueError(mode)
record('started',mode=mode,handler='SIG_DFL' if mode=='default' else 'handler')
while deadline is None or time.monotonic()<deadline:time.sleep(.01)
record('summary',exit_code=0)
