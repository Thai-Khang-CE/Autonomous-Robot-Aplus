import json,os,pathlib,signal,sys,time
b=pathlib.Path(sys.argv[1])
def record(name,**fields):
 (b/(name+'.json')).write_text(json.dumps(dict(pid=os.getpid(),pgid=os.getpgrp(),sid=os.getsid(0),monotonic_ns=time.monotonic_ns(),**fields)))
def handler(signum,_):
 record('handled',signal=signum)
 signal.signal(signal.SIGINT,signal.SIG_DFL)
 record('restored_default')
signal.signal(signal.SIGINT,handler)
record('ready')
while True:time.sleep(.01)
