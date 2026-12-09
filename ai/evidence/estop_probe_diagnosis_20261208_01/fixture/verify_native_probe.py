import os,sys,time,json,subprocess,signal,threading
from pathlib import Path
from gz.transport13 import Node
from gz.msgs10.boolean_pb2 import Boolean
from robot_aplus_rl.watchdog_readiness_probe import probe_watchdog_readiness
f=Path(__file__).resolve().parent;out=f.parent/'native_probe_verification';out.mkdir()
os.environ['GZ_PARTITION']='aplus_native_probe_'+str(os.getpid())
server_exe='/home/nvviet05/robot_aplus_ws/audit_sandbox/service_diagnostic_20261208/service_fixture'
probe_exe=Path('/home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/robot_aplus_simulation/lib/robot_aplus_simulation/watchdog_readiness_probe')
log=(out/'server.jsonl').open('x');server=subprocess.Popen([server_exe],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
rows=[];ticks=[];beats=[];end=threading.Event()
def beat():
 while not end.wait(.005): beats.append(time.monotonic_ns())
t=threading.Thread(target=beat);t.start()
try:
 node=Node();node.subscribe(Boolean,'/diagnostic/tick',lambda msg:ticks.append(time.monotonic_ns()))
 deadline=time.monotonic()+4
 while len(ticks)<5 and time.monotonic()<deadline:time.sleep(.01)
 if len(ticks)<5:raise RuntimeError('tick stream missing')
 for service in ['false','true','failure','missing']:
  start=time.monotonic_ns();error=None;accepted=False
  try:
   result=probe_watchdog_readiness(probe_exe,out/(service+'.json'),service='/diagnostic/'+service)
   accepted=result['accepted']
  except RuntimeError as exc:error=str(exc)
  stop=time.monotonic_ns()
  row={'service':service,'accepted':accepted,'expected_accept':service=='false','start_ns':start,'stop_ns':stop,'ticks_during_call':sum(start<x<stop for x in ticks),'heartbeats_during_call':sum(start<x<stop for x in beats),'error':error}
  rows.append(row);print(json.dumps(row),flush=True)
  assert accepted==(service=='false')
  assert row['ticks_during_call']>0 and row['heartbeats_during_call']>0
finally:
 end.set();t.join();node.unsubscribe('/diagnostic/tick')
 os.killpg(server.pid,signal.SIGTERM);server.wait(timeout=3);log.close()
 (out/'summary.json').write_text(json.dumps({'rows':rows,'ticks':ticks,'heartbeats':beats,'max_tick_gap_ms':max([b-a for a,b in zip(ticks,ticks[1:])] or [0])/1e6,'max_heartbeat_gap_ms':max([b-a for a,b in zip(beats,beats[1:])] or [0])/1e6},indent=2))
