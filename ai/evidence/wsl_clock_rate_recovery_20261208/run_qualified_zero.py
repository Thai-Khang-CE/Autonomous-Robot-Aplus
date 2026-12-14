import subprocess,json,time,sys
from pathlib import Path
b=Path(__file__).resolve().parent;records=[]
for i in range(1,11):
 label=f'qualified_zero_{i:02d}';start=time.monotonic_ns();row={'run':label,'started_ns':start}
 with (b/(label+'.driver.log')).open('x') as log:
  verify=subprocess.run(['/usr/bin/python3',str(b/'verify_clock_profile_v2.py'),label],stdout=log,stderr=subprocess.STDOUT)
  row['clock_profile_exit']=verify.returncode
  if verify.returncode==0:
   run=subprocess.run(['bash',str(b/'run_qualified_zero.sh'),label],stdout=log,stderr=subprocess.STDOUT);row['runtime_exit']=run.returncode
   if run.returncode==0:
    audit=subprocess.run(['/usr/bin/python3',str(b/'audit_runtime.py'),str(b/label),'--require-zero'],stdout=log,stderr=subprocess.STDOUT);row['audit_exit']=audit.returncode
 row['completed_ns']=time.monotonic_ns();row['pass']=row.get('audit_exit')==0
 records.append(row);print(json.dumps(row),flush=True)
 if not row['pass']:break
summary={'records':records,'passed':sum(r['pass'] for r in records),'failed':sum(not r['pass'] for r in records),'not_run':10-len(records),'environment_epoch_file':'calibrated_environment_epoch.json'}
with (b/'qualified_zero_outcomes.json').open('x') as f:json.dump(summary,f,indent=2)
sys.exit(0 if summary['passed']==10 else 1)
