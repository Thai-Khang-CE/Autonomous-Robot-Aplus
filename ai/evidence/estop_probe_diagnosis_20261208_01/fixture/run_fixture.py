import os,sys,json,subprocess,time,signal
from pathlib import Path
f=Path(__file__).resolve().parent; out=f.parent/"fixture_run_02"; out.mkdir()
os.environ['GZ_PARTITION']='aplus_service_diagnostic_'+str(os.getpid())
exe='/home/nvviet05/robot_aplus_ws/audit_sandbox/service_diagnostic_20261208/service_fixture'
log=(out/'fixture_server.jsonl').open('x')
server=subprocess.Popen([exe],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
results=[]
try:
 deadline=time.monotonic()+3
 while time.monotonic()<deadline and not (out/'fixture_server.jsonl').stat().st_size: time.sleep(.01)
 if server.poll() is not None: raise RuntimeError('server exited')
 for mode,service in [('native','false'),('native','true'),('native','failure'),('native','missing'),('unsubscribed','false'),('unsubscribed','true'),('unsubscribed','failure'),('unsubscribed','missing'),('subscribed','false'),('subscribed','true')]:
  cmd=[exe,'/diagnostic/'+service] if mode=='native' else [sys.executable,str(f/'client.py'),mode,service]
  r=subprocess.run(cmd,capture_output=True,text=True,timeout=7)
  (out/(mode+'_'+service+'.jsonl')).write_text(r.stdout)
  (out/(mode+'_'+service+'.stderr')).write_text(r.stderr)
  row={'mode':mode,'service':service,'returncode':r.returncode,'command':cmd}
  try:
   data=json.loads(r.stdout);row.update({k:v for k,v in data.items() if k not in ('ticks','heartbeats')})
  except ValueError: row['raw_stdout']=r.stdout
  results.append(row); print(json.dumps(row),flush=True)
finally:
 if server.poll() is None: os.killpg(server.pid,signal.SIGTERM)
 server.wait(timeout=3); log.close()
 (out/'fixture_summary.json').write_text(json.dumps({'partition':os.environ['GZ_PARTITION'],'results':results},indent=2))
