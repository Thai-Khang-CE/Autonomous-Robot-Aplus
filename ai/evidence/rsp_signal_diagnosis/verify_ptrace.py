import json,os,pathlib,re,signal,subprocess,sys,time
b=pathlib.Path(__file__).resolve().parent;d=b/'positive_control';d.mkdir()
strace=pathlib.Path('../audit_sandbox/diagnostic_tools/strace/unpacked/usr/bin/strace').resolve()
cmd=[str(strace),'--daemonize=session','--kill-on-exit','-f','-ttt','-T','-o',str(d/'native.log'),'-e','trace=execve,clone,clone3,fork,vfork,rt_sigaction,kill,tgkill,tkill,exit,exit_group','-e','signal=SIGINT,SIGTERM,SIGCHLD',sys.executable,str(b/'positive_child.py'),str(d)]
with (d/'output.log').open('x') as out:
 child=subprocess.Popen(cmd,stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
 sender=os.getpid();events=[]
 try:
  deadline=time.monotonic()+5
  while not (d/'ready.json').exists() and time.monotonic()<deadline:
   assert child.poll() is None;time.sleep(.01)
  ready=json.loads((d/'ready.json').read_text());assert ready['pid']==child.pid
  assert ready['pid']==ready['sid']==ready['pgid'] and child.pid!=os.getpgrp()
  status=pathlib.Path(f'/proc/{child.pid}/status').read_text();(d/'tracee_status.txt').write_text(status)
  (d/'sender_status.txt').write_text(pathlib.Path('/proc/self/status').read_text())
  events.append(dict(event='send_custom_handler',sender=sender,receiver=child.pid,monotonic_ns=time.monotonic_ns()));os.kill(child.pid,signal.SIGINT)
  deadline=time.monotonic()+3
  while not (d/'restored_default.json').exists() and time.monotonic()<deadline:time.sleep(.01)
  assert (d/'handled.json').exists() and (d/'restored_default.json').exists()
  events.append(dict(event='send_default_handler',sender=sender,receiver=child.pid,monotonic_ns=time.monotonic_ns()));os.kill(child.pid,signal.SIGINT)
  code=child.wait(timeout=3);assert code==-signal.SIGINT
 finally:
  if child.poll() is None:os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=3)
 (d/'events.json').write_text(json.dumps(events,indent=2))
 deadline=time.monotonic()+3
 while time.monotonic()<deadline:
  text=(d/'native.log').read_text()
  if 'killed by SIGINT' in text:break
  time.sleep(.01)
 signals=[x for x in text.splitlines() if '--- SIGINT ' in x]
 assert len(signals)==2,signals
 assert all(f'si_pid={sender}' in x and int(x.split()[0])==child.pid for x in signals),signals
 assert re.search(r'rt_sigaction\(SIGINT, \{sa_handler=0x',text)
 assert re.search(r'rt_sigaction\(SIGINT, \{sa_handler=SIG_DFL',text)
 assert 'killed by SIGINT' in text
 result=dict(result='PASS',tracee_pid=child.pid,sender_pid=sender,signal_delivery_count=len(signals),exit=code,clock='strace epoch timestamps separate from harness CLOCK_MONOTONIC',boot_id=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip(),command=cmd)
 (d/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
