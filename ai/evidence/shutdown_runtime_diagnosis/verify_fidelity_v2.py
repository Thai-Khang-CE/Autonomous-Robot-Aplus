"""Compare direct ROS entrypoint and bootstrap with identical bounded dummy launch."""
import json,os,pathlib,signal,subprocess,sys,time
b=pathlib.Path(__file__).resolve().parent;root=b/'fidelity_v2';root.mkdir()
launch=b.parent/'shutdown_contract/dummy.launch.py';records=[]
for mode in ['direct','bootstrap']:
 d=root/mode;d.mkdir();env={**os.environ,'DUMMY_MODE':'graceful','DUMMY_EVENTS':str(d/'child.jsonl'),'ROS_ENTRY_TRACE':str(d/'entry.jsonl'),'LAUNCH_EVENT_TRACE':str(d/'launch_events.jsonl'),'DIAGNOSTIC_LAUNCH_SOURCE':str(launch)}
 cli=['/opt/ros/jazzy/bin/ros2'] if mode=='direct' else [sys.executable,str(b/'ros_entry_trace_v2.py')]
 with (d/'launch.log').open('x') as out:
  child=subprocess.Popen(['timeout','-k','6s','-s','INT','90s',*cli,'launch',str(b/'diagnostic.launch.py')],env=env,stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
  assert os.getpgid(child.pid)==os.getsid(child.pid)==child.pid and child.pid!=os.getpgrp()
  try:
   deadline=time.monotonic()+7
   while not (d/'child.jsonl').exists() and time.monotonic()<deadline:
    assert child.poll() is None;time.sleep(.01)
   assert (d/'child.jsonl').exists()
   trigger=time.monotonic_ns();os.killpg(child.pid,signal.SIGINT);code=child.wait(timeout=7)
  finally:
   try:os.killpg(child.pid,signal.SIGKILL)
   except ProcessLookupError:pass
   child.wait(timeout=3)
 rows=[json.loads(x) for x in (d/'child.jsonl').read_text().splitlines()]
 result=dict(mode=mode,returncode=code,trigger_ns=trigger,signals=[r['signal'] for r in rows if r['event']=='signal'],summary=any(r['event']=='summary' for r in rows))
 assert code==0 and result['summary'];records.append(result)
 if mode=='bootstrap':
  trace=[json.loads(x) for x in (d/'entry.jsonl').read_text().splitlines()]
  assert trace[-1]['event']=='atexit'
  events=[json.loads(x) for x in (d/'launch_events.jsonl').read_text().splitlines()]
  assert any(r['event']=='shutdown_requested' for r in events)
  assert [r['returncode'] for r in events if r['event']=='process_exited']==[0]
assert records[0]['signals']==records[1]['signals']
(root/'summary.json').write_text(json.dumps(dict(result='PASS',scope='observed graceful behavior only; not general timing equivalence',runs=records),indent=2))
print(json.dumps(records))
