import json
import os
from pathlib import Path
import subprocess
import sys

repo_source = str(Path(__file__).resolve().parents[3] / "src")
sys.path.insert(0, repo_source)
from robot_aplus_rl.diagnostic_ptrace import _boot_id, _start_ticks

observer = os.getpid()
target_code = """from robot_aplus_rl.diagnostic_ptrace import authorize_optional_ptracer
import json, time
print(json.dumps(authorize_optional_ptracer()), flush=True)
time.sleep(10)
"""
env = {**os.environ, "ROBOT_APLUS_DIAGNOSTIC_PTRACER_PID": str(observer),
       "ROBOT_APLUS_DIAGNOSTIC_PTRACER_START_TICKS": _start_ticks(observer),
       "ROBOT_APLUS_DIAGNOSTIC_PTRACER_BOOT_ID": _boot_id(),
       "PYTHONPATH": repo_source}
with subprocess.Popen([sys.executable, "-c", target_code], env=env, text=True,
                      stdout=subprocess.PIPE) as target:
    try:
        authorization = json.loads(target.stdout.readline())
        syscall = Path(f"/proc/{target.pid}/task/{target.pid}/syscall").read_text().strip()
        stack = subprocess.run(["/tmp/aplus-unwind.Xd2vNL/usr/bin/eu-stack", "-p",
                                str(target.pid)], capture_output=True, text=True, timeout=4)
        print(json.dumps({"authorized": authorization, "target": target.pid,
                          "syscall": syscall, "stack_code": stack.returncode,
                          "stack": stack.stdout, "stack_stderr": stack.stderr}, indent=2))
        assert syscall and stack.returncode == 0 and "nanosleep" in stack.stdout
    finally:
        target.terminate()
