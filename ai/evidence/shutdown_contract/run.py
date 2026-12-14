from contextlib import ExitStack
import importlib.util,json,os,pathlib,signal,subprocess,sys,time
base=pathlib.Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('helper',base.parents[1]/'scripts/verify_gazebo_command_path.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
results=[]
for name,mode,legacy in [('legacy_graceful','graceful',True),('group_graceful','graceful',False),('group_delayed','delayed',False),('group_missing_summary','missing_summary',False),('group_ignores_signals','ignore',False)]:
 d=base/name;d.mkdir();os.environ['DUMMY_EVENTS']=str(d/'child.jsonl');os.environ['DUMMY_MODE']=mode
 cmd=['timeout','-k','6s','-s','INT','90s','ros2','launch',str(base/'dummy.launch.py')]
 log=(d/'launch.log').open('x');child=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 child._lifecycle_path=d/'lifecycle.jsonl';m._lifecycle(child,'started',command=cmd,members=m._group_members(child.pid))
 try:
  deadline=time.monotonic()+6
  while not (d/'child.jsonl').exists() and time.monotonic()<deadline:
   assert child.poll() is None,'launch exited before child ready';time.sleep(.02)
  assert (d/'child.jsonl').exists(),'child startup deadline'
  (d/'processes_before.json').write_text(json.dumps([dict(**v,cmd=pathlib.Path(f'/proc/{v["pid"]}/cmdline').read_bytes().replace(b'\0',b' ').decode()) for v in m._group_members(child.pid)],indent=2))
  if legacy:
   m._lifecycle(child,'signal_sent',signal='SIGINT');os.killpg(child.pid,signal.SIGINT)
   code=child.wait(timeout=7);m._lifecycle(child,'leader_wait_returned',returncode=code,members=m._group_members(child.pid))
   # Always collect this fixture's surviving descendants; this is not a new experiment.
   m.stop(child)
  else:m.stop(child)
  rows=[json.loads(x) for x in (d/'child.jsonl').read_text().splitlines()]
  receipts=[json.loads(x) for x in child._lifecycle_path.read_text().splitlines()]
  result=dict(case=name,wrapper_exit=child.returncode,child_signals=[r['signal'] for r in rows if r['event']=='signal'],summary=any(r['event']=='summary' for r in rows),forced=any(r.get('signal')=='SIGKILL' for r in receipts),final_active=receipts[-1].get('active_members'))
  assert not result['final_active']
  if mode=='ignore':assert result['forced'] and not result['summary']
  elif mode=='missing_summary':assert not result['summary']
  else:assert result['summary']
  result['fixture_expectation']='PASS';results.append(result);print(json.dumps(result),flush=True)
 finally:
  if child.poll() is None:os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=3)
  log.close()
 (base/'results.json').write_text(json.dumps(results,indent=2))
