from pathlib import Path
import json,subprocess,sys
root=Path('/home/nvviet05/robot_aplus_ws/repo');base=root/'ai/evidence/navigation_policy_pilots_20261208'
assert json.loads((base/'sac5.outcome.json').read_text())['result']=='PASS'
assert json.loads((base/'ppo5_02/independent_phase_aware_audit.json').read_text())['result']=='PASS'
outcomes=[]
for mode in ('sac15','ppo15','sac45','ppo45'):
 with (base/(mode+'.v2.driver.log')).open('x') as f:
  run=subprocess.run(['bash',str(base/'launch_one.sh'),mode],cwd=root,stdout=f,stderr=subprocess.STDOUT)
 outcomes.append({'mode':mode,'exit_code':run.returncode})
 print(json.dumps(outcomes[-1]),flush=True)
 if run.returncode:
  with (base/'remaining_stopped_on_failure.json').open('x') as f:json.dump(outcomes,f,indent=2)
  sys.exit(run.returncode)
with (base/'remaining_outcomes.json').open('x') as f:json.dump(outcomes,f,indent=2)
