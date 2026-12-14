import json,os,time,sys
from pathlib import Path
out=Path(sys.argv[1])
with out.open('x') as f:
 for _ in range(800):
  rows=[]
  for proc in Path('/proc').iterdir():
   if not proc.name.isdigit(): continue
   try:
    cmd=(proc/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')
    if not any(x in cmd for x in ('ros_command_supervisor','gz sim','gz-sim','parameter_bridge')): continue
    if 'resources.py' in cmd or 'bash' in cmd: continue
    for task in (proc/'task').iterdir():
     try:
      rows.append(dict(pid=int(proc.name),tid=int(task.name),cmd=cmd,
       stat=(task/'stat').read_text(),schedstat=(task/'schedstat').read_text(),
       wchan=(task/'wchan').read_text(),status=(task/'status').read_text()))
     except OSError: pass
   except OSError: pass
  pressure={n:Path('/proc/pressure/'+n).read_text() for n in ('cpu','memory','io')}
  f.write(json.dumps(dict(wall=time.monotonic_ns(),boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),tasks=rows,pressure=pressure,load=Path('/proc/loadavg').read_text()))+'\n')
  f.flush();time.sleep(.1)
