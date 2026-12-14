import csv,datetime,json,os,subprocess,time
from pathlib import Path
base=Path('ai/evidence/prearm_native_shutdown_qualification')
outcomes=[]
def partition_processes():
 found=[]
 for proc in Path('/proc').iterdir():
  if not proc.name.isdigit():continue
  try:
   env=(proc/'environ').read_bytes().split(b'\0')
   if any(v.startswith(b'GZ_PARTITION=robot_aplus_qualification_native_batch_') for v in env):
    found.append(dict(pid=int(proc.name),cmd=(proc/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')))
  except OSError:pass
 return found
def save():
 (base/'outcomes.json').write_text(json.dumps(outcomes,indent=2))
 with (base/'runs.csv').open('w',newline='') as f:
  columns=['run','result','manifest_sha256','stage','exit','metadata_stable_ms','status_age_ms','max_lease_age_ms','arm','stop','zero','observation_s','pid','owner_gid','error']
  w=csv.DictWriter(f,columns,extrasaction='ignore');w.writeheader();w.writerows(outcomes)
sha=subprocess.check_output(['python3',str(base/'freeze.py'),'--verify'],text=True).strip()
for index in range(1,11):
 name=f'run_{index:02}'
 entry=dict(run=name,result='FAIL',stage='precheck',manifest_sha256=sha,started_utc=datetime.datetime.now(datetime.UTC).isoformat())
 try:
  subprocess.run(['python3',str(base/'freeze.py'),'--verify'],check=True,capture_output=True)
  before=partition_processes()
  assert not before, f'leftover processes before run: {before}'
  entry['stage']='preflight'
  result=subprocess.run(['python3',str(base/'capture.py'),name,str(220+index)],stdout=(base/f'{name}_runner.log').open('x'),stderr=subprocess.STDOUT,timeout=110)
  entry['exit']=result.returncode
  assert result.returncode==0, f'preflight exit {result.returncode}'
  assert not (base/name/'capture_start.json').exists(), 'native diagnostic attached during prolonged shutdown'
  entry['stage']='validation'
  validation=subprocess.run(['python3',str(base/'validate.py'),str(base/name)],stdout=(base/name/'validation.json').open('x'),stderr=(base/name/'validation_error.log').open('x'),timeout=15)
  assert validation.returncode==0, f'validator exit {validation.returncode}'
  entry.update(json.loads((base/name/'validation.json').read_text()))
  entry['stage']='cleanup'
  deadline=time.monotonic()+3
  while partition_processes() and time.monotonic()<deadline:time.sleep(.1)
  leftovers=partition_processes()
  (base/name/'cleanup.json').write_text(json.dumps(leftovers,indent=2))
  assert not leftovers,f'leftover processes: {leftovers}'
  subprocess.run(['python3',str(base/'freeze.py'),'--verify'],check=True,capture_output=True)
  entry['result']='PASS';entry['stage']='complete'
 except Exception as exc:
  entry['result']='FAIL';entry['error']=repr(exc)
 finally:
  entry['ended_utc']=datetime.datetime.now(datetime.UTC).isoformat()
  outcomes.append(entry);save()
 print(json.dumps(entry),flush=True)
 if entry['result']!='PASS':
  break
for index in range(len(outcomes)+1,11):
 outcomes.append(dict(run=f'run_{index:02}',result='NOT RUN',stage='stopped_after_failure',manifest_sha256=sha))
save()
