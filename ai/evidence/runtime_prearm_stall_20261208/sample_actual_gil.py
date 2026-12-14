import json,os,time
from pathlib import Path
b=Path(__file__).resolve().parent;out=b/'gil_capture';deadline=time.monotonic()+110;identity=None;mem=None;fields=None;samples=0;costs=[]
p=b/'gil_01/supervisor_identity.json';trace=b/'gil_01/supervisor.jsonl'
while time.monotonic()<deadline:
 if p.exists() and trace.exists():
  try:
   events=[json.loads(x) for x in trace.read_text().splitlines()]
   gl=next(x for x in events if x['event']=='diagnostic_gil_identity')
   identity=json.loads(p.read_text());fields=gl['fields'];break
  except (OSError,ValueError,StopIteration):pass
 time.sleep(.005)
if identity is None:raise RuntimeError('no actual GIL identity')
boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip();assert identity['boot']==boot
assert Path(f"/proc/{identity['pid']}/stat").read_text().rsplit(')',1)[1].split()[19]==identity['start_ticks']
mem=os.open(f"/proc/{identity['pid']}/mem",os.O_RDONLY)
def word(address,size=8):return int.from_bytes(os.pread(mem,size,address),'little')
def state():return (word(fields['locked'],4),word(fields['last_holder']),word(fields['switch_number']))
with (out/'gil_owner_samples.jsonl').open('x',buffering=1) as f:
 while time.monotonic()<deadline:
  start=time.monotonic_ns()
  if not Path(f"/proc/{identity['pid']}").exists():break
  try:
   before=state();locked,pointer,switch=before
   tid=word(pointer+fields['native_id_offset'],fields['native_id_size']) if pointer and locked==1 else None
   after=state()
   row={'monotonic_ns':start,'before':before,'after':after,'tid':tid,'consistent':before==after and locked==1}
   if not any(before):break
   f.write(json.dumps(row)+'\n');samples+=1
  except (OSError,OverflowError) as exc:
   f.write(json.dumps({'monotonic_ns':start,'error':repr(exc)})+'\n');break
  cost=time.monotonic_ns()-start;costs.append(cost);time.sleep(max(0,.002-cost/1e9))
os.close(mem)
(out/'gil_sampler_summary.json').write_text(json.dumps({'pid':identity['pid'],'boot_id':boot,'clock':'CLOCK_MONOTONIC','samples':samples,'mean_cost_ns':sum(costs)/max(1,len(costs)),'max_cost_ns':max(costs,default=0),'no_ptrace_stop':True},indent=2))
