import os,pathlib,subprocess,time,signal,select,json
base=pathlib.Path(__file__).resolve().parent
d=base/"empty_world_sourced"
d.mkdir()
read,write=os.pipe()
child=os.fork()
if child==0:
 os.close(read)
 with (d/"server.log").open("x") as log:
  server=subprocess.Popen(["gz","sim","-s","-r",str(base/"empty_world_stack/empty.sdf")],stdout=log,stderr=log,start_new_session=True,env=dict(os.environ,GZ_PARTITION="robot_aplus_qualification_empty_native_diag_02"))
 os.write(write,str(server.pid).encode()); os.close(write)
 time.sleep(2)
 if server.poll() is not None:os._exit(3)
 out=os.open(d/"native.log",os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o644)
 os.dup2(out,1);os.dup2(out,2)
 os.execv("/tmp/aplus-unwind.Xd2vNL/usr/bin/eu-stack",["eu-stack","-p",str(server.pid)])
os.close(write)
pid=int(os.read(read,64));fd=os.pidfd_open(pid)
deadline=time.monotonic()+12
while time.monotonic()<deadline:
 done,status=os.waitpid(child,os.WNOHANG)
 if done:break
 time.sleep(.05)
else:
 os.kill(child,signal.SIGKILL);_,status=os.waitpid(child,0)
poll=select.poll();poll.register(fd,select.POLLIN)
if not poll.poll(0):signal.pidfd_send_signal(fd,signal.SIGINT)
clean=bool(poll.poll(7000))
if not clean:signal.pidfd_send_signal(fd,signal.SIGKILL)
res=dict(pid=pid,unwind_exit=os.waitstatus_to_exitcode(status),exited_within_grace=clean)
(d/"result.json").write_text(json.dumps(res));print(res)
