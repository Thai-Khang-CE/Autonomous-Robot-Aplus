import json,os,pathlib,re,select,sys,time,threading
d=pathlib.Path(sys.argv[1]); instance=pathlib.Path('/sys/kernel/tracing/instances/aplus_owner_'+str(os.getpid()))
instance.mkdir()
put=lambda p,v:(instance/p).write_text(str(v))
fd=None
try:
 put('tracing_on',0);put('trace_clock','mono');put('buffer_size_kb',1024)
 marker=instance/'trace_marker';marker.chmod(0o666)
 (d/'marker_path').write_text(str(marker))
 fd=os.open(instance/'trace_pipe',os.O_RDONLY|os.O_NONBLOCK)
 put('tracing_on',1)
 def selfmark():
  tid=threading.get_native_id()
  with marker.open('w') as f:f.write('AP_OWNER local_pid='+str(os.getpid())+' local_tid='+str(tid)+' role=controlled_worker')
  time.sleep(3)
 t=threading.Thread(target=selfmark);t.start()
 maps=[];target=set();deadline=time.monotonic()+85
 with (d/'mapping.trace').open('x') as f:
  while time.monotonic()<deadline and not (d/'stop_mapping').exists():
   if not select.select([fd],[],[],.05)[0]:continue
   try: text=os.read(fd,1048576).decode()
   except BlockingIOError:continue
   f.write(text);f.flush()
   for line in text.splitlines():
    if 'AP_OWNER' not in line:continue
    match=re.search(r'-(\d+)\s+\[.*?AP_OWNER local_pid=(\d+) local_tid=(\d+) role=(\w+)',line)
    if not match:continue
    kernel,pid,tid,role=match.groups()
    proc=pathlib.Path('/proc')/pid/'task'/tid
    try:
     status=(proc/'status').read_text()
     stat=(proc/'stat').read_text()
     ns=os.readlink(proc/'ns/pid')
    except OSError:
     status=stat=ns='process_exited_before_proc_snapshot'
    maps.append(dict(kernel_tid=int(kernel),local_pid=int(pid),local_tid=int(tid),role=role,status=status,stat=stat,namespace=ns,line=line))
    target.add(int(kernel))
    put('events/sched/sched_switch/filter',' || '.join(f'prev_pid == {v} || next_pid == {v}' for v in sorted(target)))
    for ev in ['sched_wakeup','sched_wakeup_new']:
     put('events/sched/'+ev+'/filter',' || '.join(f'pid == {v}' for v in sorted(target)))
    for ev in ['sched_switch','sched_wakeup','sched_wakeup_new']:put('events/sched/'+ev+'/enable',1)
finally:
 put('tracing_on',0)
 for ev in ['sched_switch','sched_wakeup','sched_wakeup_new']:put('events/sched/'+ev+'/enable',0)
 (d/'mappings.json').write_text(json.dumps(maps,indent=2))
 (d/'mapping_stats.txt').write_text('\n'.join(p.read_text() for p in instance.glob('per_cpu/cpu*/stats')))
 if fd is not None:os.close(fd)
 instance.rmdir()
