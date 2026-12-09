"""Bounded verification of the pre-arm initialization ordering correction."""
import json
import os
from pathlib import Path
import subprocess
import time

ROOT = Path('/home/nvviet05/robot_aplus_ws/repo')
OUT = Path(__file__).resolve().parent / 'regression_trace_completion'
OUT.mkdir(exist_ok=False)
commands = [
    ('pytest', ['/usr/bin/python3', '-m', 'pytest', 'ai/tests', '-o', 'addopts=', '-q',
                '--junitxml=' + str(OUT / 'pytest.xml')], 180),
    ('py_compile', ['/usr/bin/python3', '-m', 'py_compile',
                    'ai/scripts/verify_stage_c_navigation_prearm.py', 'ai/src/robot_aplus_rl/control_handoff_trace.py', 'ai/src/robot_aplus_rl/evidence_receipt_writer.py', 'ai/src/robot_aplus_rl/arm_handshake.py', 'ai/scripts/stage_c_failure_evidence.py'], 30),
    ('ros_build', ['colcon', '--log-base', str(OUT / 'colcon_log'), 'build',
                   '--base-paths', 'src', '--packages-select', 'robot_aplus_description',
                   'robot_aplus_simulation', '--build-base',
                   '/home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/build',
                   '--install-base',
                   '/home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install',
                   '--executor', 'sequential'], 180),
    ('diff_check', ['git', 'diff', '--check'], 30),
]
env = os.environ.copy()
env['PYTEST_DISABLE_PLUGIN_AUTOLOAD'] = '1'
for name, command, timeout in commands:
    started = time.monotonic()
    with (OUT / (name + '.stdout')).open('x') as stdout, (
            OUT / (name + '.stderr')).open('x') as stderr:
        result = subprocess.run(command, cwd=ROOT, env=env, stdout=stdout, stderr=stderr,
                                timeout=timeout)
    record = dict(command=command, exit_code=result.returncode,
                  elapsed_s=time.monotonic() - started)
    with (OUT / (name + '.result.json')).open('x') as stream:
        json.dump(record, stream, indent=2)
    print(json.dumps(record), flush=True)
    if result.returncode:
        raise SystemExit(result.returncode)
