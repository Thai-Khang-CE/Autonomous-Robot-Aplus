import json
import os
from pathlib import Path
import subprocess
import sys

from robot_aplus_rl.diagnostic_ptrace import authorize_optional_ptracer, _start_ticks

eu_stack = "/tmp/aplus-unwind.Xd2vNL/usr/bin/eu-stack"
helper_code = (
    "import os,sys; target=sys.stdin.readline().strip(); "
    "os.execv(sys.argv[1],[sys.argv[1],'-p',target])"
)
helper = subprocess.Popen(
    [sys.executable, "-c", helper_code, eu_stack],
    stdin=subprocess.PIPE,
    stdout=subprocess.PIPE,
    stderr=subprocess.PIPE,
    text=True,
)
boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
identity = authorize_optional_ptracer({
    "ROBOT_APLUS_DIAGNOSTIC_PTRACER_PID": str(helper.pid),
    "ROBOT_APLUS_DIAGNOSTIC_PTRACER_START_TICKS": _start_ticks(helper.pid),
    "ROBOT_APLUS_DIAGNOSTIC_PTRACER_BOOT_ID": boot_id,
})
helper.stdin.write(str(os.getpid()) + "\n")
helper.stdin.flush()
helper.stdin.close()
returncode = helper.wait(timeout=5)
stdout = helper.stdout.read()
stderr = helper.stderr.read()
result = {
    "authorization": identity,
    "ptrace_scope": Path("/proc/sys/kernel/yama/ptrace_scope").read_text().strip(),
    "helper_exit": returncode,
    "has_native_thread_frames": "TID" in stdout and "No frames could be shown" not in stderr,
    "stack_excerpt": stdout[:3000],
    "stderr": stderr[:1000],
}
raw_path = Path(__file__).with_name("ptrace_module_smoke.json")
raw_path.write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
if returncode != 0 or not result["has_native_thread_frames"]:
    raise SystemExit(1)