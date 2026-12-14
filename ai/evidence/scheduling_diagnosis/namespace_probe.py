import os,pathlib,time
p=pathlib.Path('/sys/kernel/tracing/instances/aplus_ns_'+str(os.getpid()))
p.mkdir()
try:
 (p/'trace_clock').write_text('mono')
 (p/'tracing_on').write_text('1')
 (p/'trace_marker').write_text('aplus_namespace_probe local_pid='+str(os.getpid()))
 (p/'tracing_on').write_text('0')
 print('local pid',os.getpid(),'namespace',os.readlink('/proc/self/ns/pid'))
 print((p/'trace').read_text())
finally:
 p.rmdir()
