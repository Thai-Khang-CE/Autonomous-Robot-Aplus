import subprocess,sys,json,time,csv
from pathlib import Path
b=Path(__file__).resolve().parent
records=[]
for index in (7,8,9):
 label=f'native_{index:02d}'
 assert not (b/label).exists()
 sampler=subprocess.Popen(['/usr/bin/python3',str(b/'sample_numbered.py'),label])
 start=time.monotonic_ns()
 with (b/(label+'.driver.log')).open('x') as log:
  result=subprocess.run(['runuser','-u','nvviet05','--','bash',str(b/'observe_numbered.sh'),label],stdout=log,stderr=subprocess.STDOUT)
 sampler.wait(timeout=110)
 row={'run':label,'exit_code':result.returncode,'started_ns':start,'completed_ns':time.monotonic_ns()}
 d=b/label;r=json.loads((d/'result.json').read_text())
 trace=[json.loads(l) for l in (d/'supervisor.jsonl').read_text().splitlines()]
 gz=[json.loads(l) for l in (d/'watchdog.jsonl').read_text().splitlines()]
 with (d/'final_commands.csv').open() as f:commands=list(csv.DictReader(f))
 row.update({'terminal':r['reason'],'arm_transitions':sum(s['event']=='arm_transition' for s in trace), 'nonzero':sum(float(s['linear_x'])!=0 or float(s['angular_z'])!=0 for s in commands),'watchdog_expirations':sum(s['event']=='watchdog_expired' for s in gz)})
 good=(row['terminal']=="RuntimeError('DIAGNOSTIC_COMPLETE_ZERO_ONLY_NO_ARM')" and row['arm_transitions']==row['nonzero']==row['watchdog_expirations']==0)
 row['diagnostic_completed']=good;records.append(row)
 with (b/(label+'.diagnostic_outcome.json')).open('x') as f:json.dump(row,f,indent=2)
 print(json.dumps(row),flush=True)
 if not good:break
with (b/'native_diagnostic_outcomes.json').open('x') as f:json.dump({'records':records,'not_run':3-len(records),'not_qualification':True},f,indent=2)
sys.exit(0 if all(x['diagnostic_completed'] for x in records) else 1)
