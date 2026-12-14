import ctypes, json, os, pathlib, subprocess, sys, time
eu="/tmp/aplus-unwind.Xd2vNL/usr/bin/eu-stack"
scope=pathlib.Path("/proc/sys/kernel/yama/ptrace_scope").read_text().strip()
helper_code="""import os,sys
target=sys.stdin.readline().strip()
os.execv(sys.argv[1],[sys.argv[1],'-p',target])
"""
helper=subprocess.Popen([sys.executable,"-c",helper_code,eu],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
target_code=f"""import ctypes, os, time
libc=ctypes.CDLL(None,use_errno=True)
rc=libc.prctl(0x59616d61,{helper.pid},0,0,0)
if rc != 0: raise OSError(ctypes.get_errno(),"PR_SET_PTRACER")
time.sleep(5)
"""
target=subprocess.Popen([sys.executable,"-c",target_code])
try:
    time.sleep(0.1)
    helper.stdin.write(str(target.pid)+"\n"); helper.stdin.flush()
    stdout,stderr=helper.communicate(timeout=3)
    result={"ptrace_scope":scope,"authorized_tracer_pid":helper.pid,
            "target_pid":target.pid,"eu_stack_exit":helper.returncode,
            "stdout":stdout[:4000],"stderr":stderr[:2000],
            "has_native_frames":("TID" in stdout and "No frames could be shown" not in stderr)}
    print(json.dumps(result,indent=2))
finally:
    if target.poll() is None: target.terminate(); target.wait(timeout=1)
    if helper.poll() is None: helper.terminate(); helper.wait(timeout=1)
