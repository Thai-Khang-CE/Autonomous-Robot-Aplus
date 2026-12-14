"""Offline proof that the bootstrap observes actual CLI KeyboardInterrupt handling."""
import json,os,pathlib,signal,subprocess,sys,time
b=pathlib.Path(__file__).resolve().parent;d=b/'offline_signal';d.mkdir()
launch=d/'wait.launch.py'
launch.write_text('from launch import LaunchDescription\nfrom launch.actions import ExecuteProcess\ndef generate_launch_description():\n return LaunchDescription([ExecuteProcess(cmd=["/usr/bin/python3","-c","import time; time.sleep(30)"],output="screen")])\n')
env={**os.environ,'ROS_ENTRY_TRACE':str(d/'entry.jsonl')}
with (d/'launch.log').open('x') as out:
 child=subprocess.Popen([sys.executable,str(b/'ros_entry_trace.py'),'launch',str(launch)],env=env,stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
 try:
  deadline=time.monotonic()+6
  while time.monotonic()<deadline:
   if 'process started with pid' in (d/'launch.log').read_text():break
   assert child.poll() is None;time.sleep(.02)
  else:raise AssertionError('dummy child not ready')
  os.kill(child.pid,signal.SIGINT);code=child.wait(timeout=7)
 finally:
  try:os.killpg(child.pid,signal.SIGKILL)
  except ProcessLookupError:pass
  child.wait(timeout=3)
rows=[json.loads(x) for x in (d/'entry.jsonl').read_text().splitlines()]
assert code==0 and rows[-1]['event']=='atexit'
assert any(x['event']=='return' and x.get('function')=='main' and x.get('value')=='0' for x in rows)
(d/'summary.json').write_text(json.dumps(dict(result='PASS',wrapper_exit=code,records=len(rows),nonzero_commands='no publishers created'),indent=2))
print('bootstrap actual ros2 launch dummy signal PASS')
