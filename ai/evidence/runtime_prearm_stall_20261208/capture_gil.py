"""Private ftrace instance; marker bind exposes only this instance's marker to UID1000."""
import json,os,re,select,subprocess,time
from pathlib import Path
b=Path(__file__).resolve().parent
out=b/'gil_capture';out.mkdir()
instance=Path('/sys/kernel/tracing/instances')/('aplus_runtime_'+str(os.getpid()))
instance.mkdir()
marker_dir=Path('/tmp')/('aplus_runtime_marker_'+str(os.getpid()));marker_dir.mkdir(mode=0o755)
marker=marker_dir/'marker';marker.touch(mode=0o600)
boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
put=lambda p,v:(instance/p).write_text(str(v))
fd=None;bound=False;child=None;mapping=None;partial='';start=time.monotonic_ns()
log=(out/'lifecycle.jsonl').open('x',buffering=1)
def event(name,**kw):log.write(json.dumps({'event':name,'monotonic_ns':time.monotonic_ns(),'clock':'CLOCK_MONOTONIC','boot_id':boot,**kw})+'\n')
try:
 put('tracing_on',0);put('trace_clock','mono');put('buffer_size_kb',2048)
 subprocess.run(['mount','--bind',str(instance/'trace_marker'),str(marker)],check=True)
 bound=True;os.chown(marker,1000,1000);marker.chmod(0o600)
 put('tracing_on',1)
 subprocess.run(['runuser','-u','nvviet05','--','/usr/bin/python3','-c',f'import os; fd=os.open({str(marker)!r},os.O_WRONLY); print(os.write(fd,b"ACCESS_CHECK\\n")); os.close(fd)'],check=True)
 event('unprivileged_marker_access_verified',marker=str(marker),instance=str(instance),trace_clock=(instance/'trace_clock').read_text())
 fd=os.open(instance/'trace_pipe',os.O_RDONLY|os.O_NONBLOCK);put('tracing_on',1)
 env=os.environ.copy();env['APLUS_SCHED_MARKER']=str(marker)
 console=(out/'driver.log').open('x')
 owner_sampler=subprocess.Popen(['/usr/bin/python3',str(b/'sample_actual_gil.py')])
 child=subprocess.Popen(['runuser','-u','nvviet05','--','bash',str(b/'observe_gil.sh'),'ppo'],env=env,stdout=console,stderr=subprocess.STDOUT)
 event('child_started',pid=child.pid)
 with (out/'scheduler.trace').open('x',buffering=1) as stream:
  while child.poll() is None:
   if select.select([fd],[],[],.01)[0]:
    try:text=os.read(fd,1048576).decode()
    except BlockingIOError:continue
    stream.write(text)
    lines=(partial+text).split('\n');partial=lines.pop()
    for line in lines:
     m=re.search(r'-(\d+)\s+\[.*?APLUS_SCHED local_pid=(\d+) local_tid=(\d+) mono_ns=(\d+)',line)
     if not m:continue
     kernel,pid,tid,stamp=map(int,m.groups())
     assert mapping is None,'unexpected duplicate marker'
     proc=Path('/proc')/str(pid);task=proc/'task'/str(tid)
     mapping={'kernel_tid':kernel,'local_pid':pid,'local_tid':tid,'marker_ns':stamp,'boot_id':boot,'trace_line':line,'status':(task/'status').read_text(),'stat':(task/'stat').read_text(),'namespace':os.readlink(task/'ns/pid')}
     (out/'mapping.json').write_text(json.dumps(mapping,indent=2))
     put('events/sched/sched_switch/filter',f'prev_pid == {kernel} || next_pid == {kernel}')
     for ev in ['sched_wakeup','sched_wakeup_new']:put('events/sched/'+ev+'/filter',f'pid == {kernel}')
     for ev in ['sched_switch','sched_wakeup','sched_wakeup_new']:put('events/sched/'+ev+'/enable',1)
     event('correct_kernel_tid_filter_enabled',**{k:mapping[k] for k in ('kernel_tid','local_pid','local_tid','marker_ns')})
  for _ in range(20):
   try:chunk=os.read(fd,1048576)
   except BlockingIOError:break
   if not chunk:break
   stream.write(chunk.decode())
 event('child_exit',returncode=child.returncode)
 owner_sampler.wait(timeout=110)
 console.close()
 if mapping:
  identity=json.loads((b/'gil_01/supervisor_identity.json').read_text())
  assert identity['pid']==mapping['local_pid'] and identity['boot']==boot
  assert mapping['stat'].rsplit(')',1)[1].split()[19]==identity['start_ticks']
  event('mapping_process_lifecycle_validated',start_ticks=identity['start_ticks'])
finally:
 put('tracing_on',0)
 for ev in ['sched_switch','sched_wakeup','sched_wakeup_new']:put('events/sched/'+ev+'/enable',0)
 (out/'per_cpu_stats.txt').write_text('\n'.join(str(p)+'\n'+p.read_text() for p in instance.glob('per_cpu/cpu*/stats')))
 if fd is not None:os.close(fd)
 if bound:subprocess.run(['umount',str(marker)],check=True)
 marker.unlink();marker_dir.rmdir();instance.rmdir()
 event('private_instance_removed',elapsed_s=(time.monotonic_ns()-start)/1e9)
 log.close()
print(json.dumps({'child_returncode':child.returncode,'mapped':mapping is not None,'out':str(out)}),flush=True)
