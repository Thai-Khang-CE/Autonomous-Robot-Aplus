"""Record only threads in a designated Gazebo partition, using a private ftrace instance."""
import json,os,pathlib,select,sys,time
out=pathlib.Path(sys.argv[1]); partition=sys.argv[2]
root=pathlib.Path('/sys/kernel/tracing/instances')
instance=root/('aplus_'+str(os.getpid()))
instance.mkdir()
def put(path,value): (instance/path).write_text(str(value))
events=['sched_switch','sched_wakeup','sched_wakeup_new']
put('tracing_on',0)
put('trace_clock','mono')
put('buffer_size_kb',1024)
log=(out/'scheduler_lifecycle.jsonl').open('x',buffering=1)
log.write(json.dumps(dict(event='start',boot=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip(),pid=os.getpid(),monotonic_ns=time.monotonic_ns(),instance=str(instance),clock=(instance/'trace_clock').read_text()))+'\n')
fd=os.open(instance/'trace_pipe',os.O_RDONLY|os.O_NONBLOCK)
target=set(); until=time.monotonic()+95
try:
 with (out/'scheduler.trace').open('x',buffering=1) as stream:
  while time.monotonic()<until and not (out/'stop_scheduler').exists():
   found=set()
   for proc in pathlib.Path('/proc').iterdir():
    if not proc.name.isdigit(): continue
    try:
     env=(proc/'environ').read_bytes().split(b'\0')
     if ('GZ_PARTITION='+partition).encode() not in env: continue
     cmd=(proc/'cmdline').read_bytes().replace(b'\0',b' ')
     if not (b'ros_command_supervisor' in cmd or b'/parameter_bridge' in cmd): continue
     if b'bash' in cmd: continue
     for task in (proc/'task').iterdir(): found.add(int(task.name))
    except OSError: pass
   if found and found!=target:
    target=found
    for name in events: put('events/sched/'+name+'/enable',0)
    put('events/sched/sched_switch/filter',' || '.join(f'prev_pid == {v} || next_pid == {v}' for v in sorted(found)))
    for name in events[1:]: put('events/sched/'+name+'/filter',' || '.join(f'pid == {v}' for v in sorted(found)))
    for name in events: put('events/sched/'+name+'/enable',1)
    put('tracing_on',1)
    log.write(json.dumps(dict(event='filter',monotonic_ns=time.monotonic_ns(),tids=sorted(target)))+'\n')
   ready,_,_=select.select([fd],[],[],.04)
   if ready:
    try: stream.write(os.read(fd,1048576).decode())
    except BlockingIOError: pass
finally:
 put('tracing_on',0)
 for name in events: put('events/sched/'+name+'/enable',0)
 with (out/'scheduler_stats.txt').open('x') as f:
  for stat in instance.glob('per_cpu/cpu*/stats'): f.write(str(stat)+'\n'+stat.read_text())
 log.write(json.dumps(dict(event='end',monotonic_ns=time.monotonic_ns(),timed_out=time.monotonic()>=until))+'\n');log.close()
 os.close(fd)
 instance.rmdir()
