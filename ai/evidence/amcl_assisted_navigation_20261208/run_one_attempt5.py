from pathlib import Path
import json,subprocess,sys,time
root=Path('/home/nvviet05/robot_aplus_ws/repo')
base=root/'ai/evidence/amcl_assisted_navigation_20261208'
mode=sys.argv[1]
assert mode in ('moving_stop','sac08','ppo08','sac5','ppo5','sac45','ppo45','sacfull','ppofull')
started=time.monotonic_ns()
run=subprocess.run(['bash',str(base/'run_attempt5.sh'),mode],cwd=root)
record={'mode':mode,'started_monotonic_ns':started,'finished_monotonic_ns':time.monotonic_ns(),'runtime_exit_code':run.returncode}
if run.returncode == 0:
 auditor='audit_assisted_motion.py'
 args=['python3',str(base/auditor),str(base/(mode+'_05')), '--baseline', str(root/'ai/evidence/map_localization_adapter_20261208/localized_loss_04')]
 if mode=='zero':args.append('--require-zero')
 with (base/(mode+'.attempt5.audit.log')).open('x') as stream:
  audit=subprocess.run(args,cwd=root,stdout=stream,stderr=subprocess.STDOUT)
 record['audit_exit_code']=audit.returncode
record['result']='PASS' if record['runtime_exit_code']==0 and record.get('audit_exit_code')==0 else 'FAIL'
with (base/(mode+'.attempt5.outcome.json')).open('x') as stream:json.dump(record,stream,indent=2)
print(json.dumps(record,indent=2))
sys.exit(0 if record['result']=='PASS' else 1)
