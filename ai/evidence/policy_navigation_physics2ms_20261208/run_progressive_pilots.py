from pathlib import Path
import json,subprocess,sys
root=Path('/home/nvviet05/robot_aplus_ws/repo');base=root/'ai/evidence/policy_navigation_physics2ms_20261208'
assert json.loads((base/'zero_01.clock_guard_summary.json').read_text())['result']=='PASS'
for mode in ('sac5','ppo5','sac45','ppo45'):
 with (base/(mode+'.driver.log')).open('x') as f:
  run=subprocess.run(['python3',str(base/'run_with_clock_guard.py'),mode],cwd=root,stdout=f,stderr=subprocess.STDOUT)
 print(json.dumps({'mode':mode,'exit_code':run.returncode}),flush=True)
 if run.returncode:
  with (base/'progression_stopped_on_failure.json').open('x') as f:json.dump({'mode':mode,'exit_code':run.returncode},f,indent=2)
  sys.exit(run.returncode)
with (base/'progressive_pilots_pass.json').open('x') as f:json.dump({'result':'PASS','modes':['sac5','ppo5','sac45','ppo45'],'no_goal_completion_claim':True},f,indent=2)
