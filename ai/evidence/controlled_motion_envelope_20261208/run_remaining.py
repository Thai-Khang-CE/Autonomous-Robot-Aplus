from pathlib import Path
import json,csv,subprocess,sys
root=Path('/home/nvviet05/robot_aplus_ws/repo');base=root/'ai/evidence/controlled_motion_envelope_20261208'
r=json.loads((base/'arc07.v3.outcome.json').read_text());assert r['result']=='PASS'
d=base/'arc07_03';q=json.loads((d/'result.json').read_text())['motion_envelope_qualification']
rows=list(csv.DictReader((d/'odometry_samples.csv').open()))
v=max(float(r['linear_mps']) for r in rows);w=max(abs(float(r['angular_radps'])) for r in rows)
assert v>=.9*q['candidate_linear_mps'] and w>=.9*abs(q['candidate_angular_radps'])
with (d/'measured_envelope.json').open('x') as f:json.dump({'linear_peak_mps':v,'angular_peak_radps':w,'target_caps_observed_in_odometry':True},f,indent=2)
outcomes=[]
for mode in ('arc07negative','straight07','spinpositive','spinnegative'):
 with (base/(mode+'.driver.log')).open('x') as stream:
  run=subprocess.run(['bash',str(base/'launch_one.sh'),mode],cwd=root,stdout=stream,stderr=subprocess.STDOUT)
 outcome={'mode':mode,'exit_code':run.returncode}
 outcomes.append(outcome)
 print(json.dumps(outcome),flush=True)
 if run.returncode:
  with (base/'remaining_stopped_on_failure.json').open('x') as f:json.dump(outcomes,f,indent=2)
  sys.exit(run.returncode)
with (base/'remaining_outcomes.json').open('x') as f:json.dump(outcomes,f,indent=2)
