from pathlib import Path
import json, subprocess, time, hashlib, sys
r=Path('/home/nvviet05/robot_aplus_ws/repo');e=Path(__file__).resolve().parent
out=e/'strict_zero_qualification';out.mkdir()
v=r.parent/'audit_sandbox/ai_source/.venv';overlay=r.parent/'audit_sandbox/arm_probe_verification_20261208/install/setup.bash'
manifest=json.loads((e/'current_source_manifest.json').read_text())
results=[]
for number in range(1,11):
 for name,digest in manifest.items():
  if hashlib.sha256((r/name).read_bytes()).hexdigest()!=digest:raise RuntimeError('source changed: '+name)
 run=out/('run_%02d'%number)
 cmd='source '+str(overlay)+' && export PYTHONPATH='+str(v/'lib/python3.12/site-packages')+':'+str(r/'ai/src')+':'+str(r/'ai/scripts')+':$PYTHONPATH && timeout -s INT -k 12s 120s /usr/bin/python3 ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/configs/stage_c/scenario_manifest.unique_v3.yaml --scenario-id open-validation-00-00 --output '+str(run)
 started=time.monotonic_ns()
 with (out/('run_%02d.console.log'%number)).open('x') as log:
  x=subprocess.run(['bash','-lc',cmd],cwd=r,stdout=log,stderr=subprocess.STDOUT,timeout=145)
 result=json.loads((run/'result.json').read_text()) if (run/'result.json').exists() else {}
 row={'run':number,'command':cmd,'exit_code':x.returncode,'started_ns':started,'completed_ns':time.monotonic_ns(),'result':result.get('result','MISSING'),'reason':result.get('reason'),'final_commands':result.get('final_command_count'),'nonzero_final':result.get('nonzero_final_command_count')}
 if x.returncode==0 and row['result']=='PASS':
  watchdog=[json.loads(line) for line in (run/'watchdog.jsonl').read_text().splitlines()]
  row['watchdog_expiration_count']=sum(x['event']=='watchdog_expired' for x in watchdog)
  row['max_lease_age_ms']=max(x.get('command_age_ms',-1) for x in watchdog)
  row['max_ground_truth_drift_m']=result['max_ground_truth_drift_m']
  row['max_ground_truth_yaw_change_rad']=result['max_ground_truth_yaw_change_rad']
  row['source_age_ms']=result['max_watchdog_status_source_age_observed_ms']
  if row['watchdog_expiration_count'] or row['nonzero_final'] or row['max_ground_truth_drift_m']>0.001 or row['max_ground_truth_yaw_change_rad']>0.001:
   row['result']='FAIL_AUDIT'
 results.append(row)
 with (out/'outcomes.jsonl').open('a') as log:log.write(json.dumps(row)+'\n');log.flush()
 print(json.dumps({k:v for k,v in row.items() if k!='command'}),flush=True)
 if x.returncode!=0 or row['result']!='PASS':
  print('STOP: first failed safety gate; remaining runs NOT RUN',flush=True)
  break
summary={'attempted':len(results),'passed':sum(x['result']=='PASS' for x in results),'required':10,'result':'PASS' if len(results)==10 and all(x['result']=='PASS' for x in results) else 'BLOCKED','outcomes':results}
(out/'summary.json').write_text(json.dumps(summary,indent=2))
sys.exit(0 if summary['result']=='PASS' else 1)
