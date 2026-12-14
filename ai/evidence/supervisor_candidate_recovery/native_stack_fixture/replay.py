import json, os, pathlib, signal, subprocess, sys, time
base=pathlib.Path(__file__).resolve().parent
out=base/"instrumented_replay"
out.mkdir()
cmd=(base/"invocation.sh").read_text().replace("ROS_DOMAIN_ID=207","ROS_DOMAIN_ID=209").replace("native_shutdown_01","native_shutdown_replay_01").replace("exec timeout","timeout")
cmd=cmd.replace("source /opt/ros", "source /opt/ros",1)
cmd=cmd.replace("timeout --preserve","set +e\ntimeout --preserve")+'rc=$?\nprintf "%s\\n" "$rc" > "$1/probe.exit"\nexit "$rc"\n'
(out/"invocation.sh").write_text(cmd)
def readrows(p):
 try:return [json.loads(x) for x in p.read_text().splitlines()]
 except (FileNotFoundError,ValueError):return []
def collect():
 with (out/"probe.log").open("x") as log:
  runner=subprocess.Popen(["bash",str(out/"invocation.sh"),str(out)],stdout=log,stderr=log)
 while runner.poll() is None:
  time.sleep(.05)
  grace=next((e for e in readrows(out/"launch.log.lifecycle.jsonl") if e["event"]=="grace_started"),None)
  if not grace or time.monotonic_ns()-grace["grace_started_monotonic_ns"]<3_000_000_000:continue
  try:
   identity=json.loads((out/"loaded_plugin_identity.json").read_text())["process_identity"]
   pid=identity["pid"]
   fields=pathlib.Path(f"/proc/{pid}/stat").read_text().rsplit(")",1)[1].split()
   if fields[19]!=identity["start_ticks"] or int(fields[2])!=grace["pgid"] or fields[0]=="Z":continue
   if grace["boot_id"]!=pathlib.Path("/proc/sys/kernel/random/boot_id").read_text().strip():raise RuntimeError("boot changed")
   (out/"capture_start.json").write_text(json.dumps(dict(pid=pid,start_ticks=fields[19],monotonic_ns=time.monotonic_ns())))
   fd=os.open(out/"native.log",os.O_CREAT|os.O_EXCL|os.O_WRONLY,0o644)
   os.dup2(fd,1);os.dup2(fd,2)
   os.execv("/tmp/aplus-unwind.Xd2vNL/usr/bin/eu-stack",["eu-stack","-p",str(pid)])
  except (FileNotFoundError,ProcessLookupError):continue
 return runner.returncode
if __name__=="__main__":
 observer=os.fork()
 if observer==0:os._exit(collect())
 deadline=time.monotonic()+140
 while time.monotonic()<deadline:
  done,status=os.waitpid(observer,os.WNOHANG)
  if done:break
  time.sleep(.1)
 else:
  os.kill(observer,signal.SIGKILL);_,status=os.waitpid(observer,0)
 (out/"observer.exit").write_text(str(os.waitstatus_to_exitcode(status)))
 while time.monotonic()<deadline and not (out/"probe.exit").exists():time.sleep(.1)
 print("probe", (out/"probe.exit").read_text() if (out/"probe.exit").exists() else "MISSING","stack",(out/"native.log").exists())
