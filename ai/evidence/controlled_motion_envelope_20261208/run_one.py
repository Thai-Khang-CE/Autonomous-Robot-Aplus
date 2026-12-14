from pathlib import Path
import json,subprocess,sys,time,csv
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
if run.returncode == 0 and record.get('audit_exit_code') == 0 and mode != 'zero':
 d=base/(mode+'_03')
 result=json.loads((d/'result.json').read_text())
 q=result['motion_envelope_qualification']
 rows=list(csv.DictReader((d/'odometry_samples.csv').open()))
 v=max(float(r['linear_mps']) for r in rows)
 w=max(abs(float(r['angular_radps'])) for r in rows)
 reached=(v >= .9*q['candidate_linear_mps'] and w >= .9*abs(q['candidate_angular_radps']))
 peak={'linear_peak_mps':v,'angular_peak_radps':w,'target_caps_observed_in_odometry':reached}
 with (d/'measured_envelope.json').open('x') as stream:json.dump(peak,stream,indent=2)
 record['measured_envelope']=peak
 if not reached:record['audit_exit_code']=1
record['result']='PASS' if record['runtime_exit_code']==0 and record.get('audit_exit_code')==0 else 'FAIL'
with (base/(mode+'.v3.outcome.json')).open('x') as stream:json.dump(record,stream,indent=2)
print(json.dumps(record,indent=2))
sys.exit(0 if record['result']=='PASS' else 1)
