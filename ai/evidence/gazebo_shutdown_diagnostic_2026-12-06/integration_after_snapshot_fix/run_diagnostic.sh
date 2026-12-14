#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
E=ai/evidence/gazebo_shutdown_diagnostic_2026-12-06/integration_after_snapshot_fix
python3 "$E/freeze.py" --verify
python3 - <<'PY' > "$E/proc_snapshot_capability.json"
import importlib.util,json,signal,subprocess,sys
from pathlib import Path
p=Path('ai/scripts/verify_gazebo_command_path.py')
s=importlib.util.spec_from_file_location('cmd_path',p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
child=subprocess.Popen([sys.executable,'-c','import time; time.sleep(30)'],start_new_session=True)
try:
 snap=m._thread_diagnostics(child.pid)
 out=next(x for x in snap['processes'] if x['pid']==child.pid)
 assert out['threads'] and all('wchan' in t and 'syscall' in t for t in out['threads'])
 print(json.dumps(snap,indent=2))
finally:
 child.send_signal(signal.SIGTERM); child.wait(timeout=2)
PY
set +e
bash "$E/run_one.sh" run_01 193 > "$E/run_01_runner.log" 2>&1
runner_rc=$?
set -e
mkdir -p "$E/run_01"
printf '%s\n' "$runner_rc" > "$E/run_01/runner_exit"
set +e
python3 "$E/validate.py" "$E/run_01" > "$E/run_01/validation.json" 2> "$E/run_01/validation_error.log"
validator_rc=$?
set -e
printf 'runner=%s\nvalidator=%s\n' "$runner_rc" "$validator_rc" > "$E/run_01/exit_codes.txt"
python3 "$E/freeze.py" --verify >> "$E/run_01/exit_codes.txt" 2>&1
exit 0
