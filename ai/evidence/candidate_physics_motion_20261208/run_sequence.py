from pathlib import Path
import json,subprocess,sys
root=Path('/home/nvviet05/robot_aplus_ws/repo');base=root/'ai/evidence/candidate_physics_motion_20261208'
assert json.loads((base/'zero.outcome.json').read_text())['result']=='PASS'
outcomes=[]
for mode in ('arc05','arc07','arc07negative','straight07','spinpositive','spinnegative'):
 with (base/(mode+'.driver.log')).open('x') as f:
  run=subprocess.run(['bash',str(base/'launch_one.sh'),mode],cwd=root,stdout=f,stderr=subprocess.STDOUT)
 outcome={'mode':mode,'exit_code':run.returncode};outcomes.append(outcome)
 print(json.dumps(outcome),flush=True)
 if run.returncode:
  with (base/'stopped_on_failure.json').open('x') as f:json.dump(outcomes,f,indent=2)
  sys.exit(run.returncode)
with (base/'sequence_outcomes.json').open('x') as f:json.dump(outcomes,f,indent=2)
