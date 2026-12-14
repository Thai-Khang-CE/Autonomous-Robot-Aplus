import json,mmap,os,struct,subprocess,sys,time
from pathlib import Path
base=Path(__file__).resolve().parent
out=base/"actual_supervisor_01";out.mkdir(exist_ok=False)
boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip()
stack_out=(out/"native_stack.txt").open("x");stack_err=(out/"native_stack.stderr").open("x")
helper=subprocess.Popen([sys.executable,"-c","import os,sys;p=sys.stdin.readline().strip();os.execv(sys.argv[1],[sys.argv[1],'-p',p])","/tmp/aplus-unwind.Xd2vNL/usr/bin/eu-stack"],stdin=subprocess.PIPE,stdout=stack_out,stderr=stack_err,text=True)
env=os.environ.copy();env.update(ROBOT_APLUS_DIAGNOSTIC_PTRACER_PID=str(helper.pid),ROBOT_APLUS_DIAGNOSTIC_PTRACER_START_TICKS=Path(f"/proc/{helper.pid}/stat").read_text().rsplit(")",1)[1].split()[19],ROBOT_APLUS_DIAGNOSTIC_PTRACER_BOOT_ID=boot)
children=[];shared=None;trigger=None;samples=[]
try:
    for role in ["receiver","sender"]:
        log=(out/(role+".log")).open("x")
        children.append(subprocess.Popen([sys.executable,str(base/"actual_supervisor_fixture.py"),role,str(out)],env=env,stdout=log,stderr=subprocess.STDOUT))
    deadline=time.monotonic()+40
    has_requested_stop=False
    while any(c.poll() is None for c in children) and time.monotonic()<deadline:
        if children[0].poll() is not None and not has_requested_stop:
            children[1].terminate();has_requested_stop=True
        if shared is None and (out/"publish_state.bin").exists():
            f=(out/"publish_state.bin").open("rb");shared=mmap.mmap(f.fileno(),32,access=mmap.ACCESS_READ)
        if shared is not None:
            pid,seq,begin,end=struct.unpack_from("QQQQ",shared)
            now=time.monotonic_ns()
            if pid and begin and not end and now-begin>20_000_000:
                proc=Path(f"/proc/{pid}/task/{pid}")
                sample=dict(monotonic_ns=now,pid=pid,sequence=seq,begin_ns=begin,syscall=(proc/"syscall").read_text(),wchan=(proc/"wchan").read_text())
                samples.append(sample)
                if trigger is None and now-begin>50_000_000:
                    trigger=sample
                    (out/"trigger.json").write_text(json.dumps(dict(boot_id=boot,**sample),indent=2))
                    helper.stdin.write(str(pid)+"\n");helper.stdin.flush();helper.stdin.close()
        time.sleep(.005)
finally:
    for c in children:
        if c.poll() is None: c.terminate()
        try:c.wait(timeout=3)
        except subprocess.TimeoutExpired:c.kill();c.wait()
    if helper.poll() is None:
        if trigger:
            try:helper.wait(timeout=3)
            except subprocess.TimeoutExpired:helper.kill();helper.wait()
        else:helper.terminate();helper.wait()
    (out/"observer.json").write_text(json.dumps(dict(boot_id=boot,child_exits=[c.returncode for c in children],trigger=trigger,samples=samples,native_exit=helper.returncode),indent=2))
    stack_out.close();stack_err.close()
