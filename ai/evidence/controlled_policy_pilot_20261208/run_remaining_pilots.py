"""Execute the predeclared pilot sequence, stop on the first failed gate."""
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path('/home/nvviet05/robot_aplus_ws/repo')
BASE=Path(__file__).resolve().parent
outcomes=[]
for mode in ('ppo15','sac25','ppo25'):
    start=time.monotonic_ns()
    row={'mode':mode,'started_monotonic_ns':start}
    with (BASE/(mode+'.driver.log')).open('x') as log:
        runtime=subprocess.run(['bash',str(BASE/'run.sh'),mode],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        row['runtime_exit']=runtime.returncode
        if runtime.returncode==0:
            audit=subprocess.run(['/usr/bin/python3',str(BASE/'audit_pilot.py'),str(BASE/(mode+'_01')),
                                  '--baseline',str(BASE/'zero_01')],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
            row['audit_exit']=audit.returncode
    row['completed_monotonic_ns']=time.monotonic_ns()
    row['pass']=row.get('audit_exit')==0
    outcomes.append(row)
    with (BASE/(mode+'.outcome.json')).open('x') as f:json.dump(row,f,indent=2)
    print(json.dumps(row),flush=True)
    if not row['pass']:
        break
summary={'outcomes':outcomes,'not_run_modes':[m for m in ('ppo15','sac25','ppo25') if m not in [r['mode'] for r in outcomes]],
         'prior_sac15_audit':'PASS, recorded separately','retry_count':0}
with (BASE/'bounded_pilot_outcomes.json').open('x') as f:json.dump(summary,f,indent=2)
sys.exit(0 if len(outcomes)==3 and all(r['pass'] for r in outcomes) else 1)
