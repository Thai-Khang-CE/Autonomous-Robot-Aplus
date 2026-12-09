"""Read-only distro-local /proc sampler; no ptrace stops and no PID namespace conversion."""
import json, os, time
from pathlib import Path
b=Path(__file__).resolve().parent
boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
(b/'sampler_ready_05.json').write_text(json.dumps({'pid':os.getpid(),'boot':boot,'clock':'CLOCK_MONOTONIC','interval_s':.005}))
identity=None; costs=[]; n=0; started=time.monotonic(); previous_syscall=None; syscall_since=None
with (b/'proc_samples_05.jsonl').open('x',buffering=1) as out:
 while time.monotonic()-started<100 and not (b/'stop_sampler_05').exists():
  begin=time.monotonic_ns()
  p=b/'observation_05/supervisor_identity.json'
  try:
   if identity is None and p.exists():
    identity=json.loads(p.read_text()); assert identity['boot']==boot
    proc=Path('/proc')/str(identity['pid'])
    fields=(proc/'stat').read_text().rsplit(')',1)[1].split()
    assert fields[19]==identity['start_ticks']
    (b/'sampled_identity_05.json').write_text(json.dumps({**identity,'pid_namespace':os.readlink(proc/'ns/pid'),'task_status':(proc/'task'/str(identity['pid'])/'status').read_text()},indent=2))
   if identity is not None:
    proc=Path('/proc')/str(identity['pid'])
    fields=(proc/'stat').read_text().rsplit(')',1)[1].split()
    assert fields[19]==identity['start_ticks']
    task=proc/'task'/str(identity['pid'])
    status=(task/'status').read_text()
    row={'clock':'CLOCK_MONOTONIC','boot_id':boot,'monotonic_ns':begin,'pid':identity['pid'],'tid':identity['pid'],
         'schedstat':(task/'schedstat').read_text().split(),'syscall':(task/'syscall').read_text().strip(),
         'wchan':(task/'wchan').read_text().strip(),'task_stat':(task/'stat').read_text(),
         'ctxt':[s for s in status.splitlines() if 'ctxt_switches' in s]}
    if n%20==0:
     row['threads']=[{'tid':int(t.name),'stat':(t/'stat').read_text(),'schedstat':(t/'schedstat').read_text().split(),'wchan':(t/'wchan').read_text().strip()} for t in (proc/'task').iterdir()]
     row['loadavg']=Path('/proc/loadavg').read_text().strip()
     row['cpu_pressure']=Path('/proc/pressure/cpu').read_text().strip()
     row['memory_pressure']=Path('/proc/pressure/memory').read_text().strip()
    out.write(json.dumps(row)+'\n');n+=1
  except FileNotFoundError:
   if identity is not None: break
  except Exception as exc:
   out.write(json.dumps({'event':'sample_error','monotonic_ns':time.monotonic_ns(),'error':repr(exc)})+'\n')
  costs.append(time.monotonic_ns()-begin)
  time.sleep(max(0,.005-(time.monotonic_ns()-begin)/1e9))
(b/'sampler_summary_05.json').write_text(json.dumps({'samples':n,'boot':boot,'elapsed_s':time.monotonic()-started,'sample_cost_max_ms':max(costs,default=0)/1e6,'sample_cost_mean_ms':sum(costs)/max(1,len(costs))/1e6},indent=2))
