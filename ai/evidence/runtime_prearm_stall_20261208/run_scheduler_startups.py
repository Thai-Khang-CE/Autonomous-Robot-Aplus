import subprocess,json,time,sys
from pathlib import Path
b=Path(__file__).resolve().parent
records=[]
for i in range(1,11):
 label=f'scheduler_startup_{i:02d}';start=time.monotonic_ns()
 with (b/(label+'.capture_driver.log')).open('x') as log:
  capture=subprocess.run(['/usr/bin/python3',str(b/'capture_scheduler_startup.py'),label],stdout=log,stderr=subprocess.STDOUT)
 row={'run':label,'capture_exit':capture.returncode,'started_ns':start,'completed_ns':time.monotonic_ns()}
 if capture.returncode==0:
  with (b/(label+'.analysis_driver.log')).open('x') as log:
   analyze=subprocess.run(['/usr/bin/python3',str(b/'analyze_scheduler_startup.py'),label],stdout=log,stderr=subprocess.STDOUT)
  row['analysis_exit']=analyze.returncode
  if analyze.returncode==0:
   a=json.loads((b/(label+'_capture')/'analysis.json').read_text());r=json.loads((b/label/'result.json').read_text())
   row.update({'terminal':r['reason'],'max_publish_gap_ms':a['max_publish_gap_ms'],'max_runqueue_ms':a['max_known_runqueue_ms'],'max_blocked_ms':a['max_known_blocked_ms'],'watchdog_expirations':a['watchdog_expirations'],'zero_final':a['zero_final_rows'],'arm_attempts':a['arm_attempts']})
   row['diagnostic_completed']=(r['reason']=="RuntimeError('DIAGNOSTIC_COMPLETE_ZERO_ONLY_NO_ARM')" and not a['watchdog_expirations'] and a['arm_attempts']==0)
 with (b/(label+'.outcome.json')).open('x') as f:json.dump(row,f,indent=2)
 records.append(row);print(json.dumps(row),flush=True)
 if not row.get('diagnostic_completed'):break
with (b/'scheduler_startup_outcomes.json').open('x') as f:json.dump({'records':records,'not_run':10-len(records),'not_motion_qualification':True},f,indent=2)
sys.exit(0 if all(x.get('diagnostic_completed') for x in records) else 1)
