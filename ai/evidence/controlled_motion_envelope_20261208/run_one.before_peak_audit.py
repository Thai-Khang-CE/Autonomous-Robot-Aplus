from pathlib import Path
import json,subprocess,sys,time
root=Path('/home/nvviet05/robot_aplus_ws/repo')
base=root/'ai/evidence/controlled_motion_envelope_20261208'
mode=sys.argv[1]
assert mode in ('zero','arc05','arc07','arc07negative','straight07','spinpositive','spinnegative')
started=time.monotonic_ns()
run=subprocess.run(['bash',str(base/'run.sh'),mode],cwd=root)
record={'mode':mode,'started_monotonic_ns':started,'finished_monotonic_ns':time.monotonic_ns(),'runtime_exit_code':run.returncode}
if run.returncode == 0:
 args=['python3',str(base/'audit_envelope.py'),str(base/(mode+'_03'))]
 if mode=='zero':args.append('--require-zero')
 with (base/(mode+'.v3.audit.log')).open('x') as stream:
  audit=subprocess.run(args,cwd=root,stdout=stream,stderr=subprocess.STDOUT)
 record['audit_exit_code']=audit.returncode
record['result']='PASS' if record['runtime_exit_code']==0 and record.get('audit_exit_code')==0 else 'FAIL'
with (base/(mode+'.v3.outcome.json')).open('x') as stream:json.dump(record,stream,indent=2)
print(json.dumps(record,indent=2))
sys.exit(0 if record['result']=='PASS' else 1)
