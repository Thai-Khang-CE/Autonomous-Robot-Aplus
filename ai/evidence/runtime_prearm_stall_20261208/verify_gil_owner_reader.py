import os,json,time,subprocess,struct
from pathlib import Path
b=Path(__file__).resolve().parent;out=b/'gil_owner_fixture';out.mkdir(mode=0o700);os.chown(out,1000,1000)
child=subprocess.Popen(['runuser','-u','nvviet05','--','/usr/bin/python3',str(b/'gil_owner_fixture.py'),str(out)])
deadline=time.monotonic()+5
while not (out/'identity.json').exists() and time.monotonic()<deadline:time.sleep(.002)
i=json.loads((out/'identity.json').read_text());assert i['boot']==Path('/proc/sys/kernel/random/boot_id').read_text().strip()
assert Path(f"/proc/{i['pid']}/stat").read_text().rsplit(')',1)[1].split()[19]==i['start_ticks']
mem=os.open(f"/proc/{i['pid']}/mem",os.O_RDONLY);fields=i['fields']
def word(address,size=8):return int.from_bytes(os.pread(mem,size,address),'little')
def state():return (word(fields['locked'],4),word(fields['last_holder']),word(fields['switch_number']))
samples=[];(out/'go').touch()
while child.poll() is None:
 start=time.monotonic_ns()
 try:
  before=state();locked,pointer,switch=before
  tid=word(pointer+fields['native_id_offset'],fields['native_id_size']) if pointer and locked==1 else None
  after=state()
  samples.append({'monotonic_ns':start,'before':before,'after':after,'tid':tid,'consistent':before==after and locked==1})
 except (OSError,OverflowError) as e:samples.append({'monotonic_ns':start,'error':repr(e)})
 time.sleep(.002)
os.close(mem);child.wait(timeout=2)
h=json.loads((out/'holder.json').read_text());end=json.loads((out/'released.json').read_text())
valid=[s for s in samples if s.get('consistent') and h['start_ns']<s['monotonic_ns']<end['end_ns'] and s['tid']==h['tid']]
assert len(valid)>=10,(len(valid),h)
with (out/'samples.jsonl').open('x') as f:
 for s in samples:f.write(json.dumps(s)+'\n')
r={'result':'PASS','child_exit':child.returncode,'expected_tid':h['tid'],'consistent_holder_samples':len(valid),'raw_samples':len(samples),'no_ptrace_stop':True,'clock':'CLOCK_MONOTONIC','limitations':'double-read consistency and switch counter reduce races; no ownership claim when unlocked, pointer unreadable or values change'}
(out/'result.json').write_text(json.dumps(r,indent=2));print(json.dumps(r))
