"""Fault fixture: independent GNU timeout kills its isolated group without helper intervention."""
import importlib.util,json,os,pathlib,subprocess,sys,time
b=pathlib.Path(__file__).resolve().parent;d=b/'timeout_fallback';d.mkdir()
spec=importlib.util.spec_from_file_location('helper',b.parents[1]/'scripts/verify_gazebo_command_path.py');h=importlib.util.module_from_spec(spec);spec.loader.exec_module(h)
program=d/'ignore.py';program.write_text('import os,pathlib,signal,time\nsignal.signal(signal.SIGINT,signal.SIG_IGN)\nsignal.signal(signal.SIGTERM,signal.SIG_IGN)\nos.fork()\npathlib.Path('+repr(str(d)) +',"ready_"+str(os.getpid())).write_text(str(os.getpgrp()))\ntime.sleep(30)\n')
strace=pathlib.Path('../audit_sandbox/diagnostic_tools/strace/unpacked/usr/bin/strace').resolve()
cmd=[str(strace),'--daemonize=session','-f','-ttt','-o',str(d/'native.log'),'-e','trace=kill,tgkill,exit_group','timeout','-k','6s','-s','INT','1s',sys.executable,str(program)]
with (d/'output.log').open('x') as out:
 start=time.monotonic();child=subprocess.Popen(cmd,stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
 assert os.getsid(child.pid)==os.getpgid(child.pid)==child.pid and child.pid!=os.getpgrp()
 try:code=child.wait(timeout=10)
 finally:
  if child.poll() is None:
   os.killpg(child.pid,9);child.wait(timeout=2)
 elapsed=time.monotonic()-start
 deadline=time.monotonic()+2
 while time.monotonic()<deadline:
  text=(d/'native.log').read_text()
  if 'kill(0, SIGKILL)' in text:break
  time.sleep(.02)
 members=h._group_members(child.pid)
 assert code==-9 and not any(x['state']!='Z' for x in members)
 assert 'kill(0, SIGKILL)' in text
 assert 6.5<=elapsed<=9
 (d/'summary.json').write_text(json.dumps(dict(result='PASS',exit=code,elapsed_s=elapsed,members=members,helper_signal_calls=0,production_timeout_unchanged='90s for policy preflight; 1s here only injects expiry, kill-after remains 6s',command=cmd),indent=2))
 print('independent timeout group-kill PASS')
