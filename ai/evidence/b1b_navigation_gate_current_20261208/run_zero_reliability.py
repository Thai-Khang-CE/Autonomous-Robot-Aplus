"""Current-source validation-world zero-only qualification; no automatic retry."""
import json
from pathlib import Path
import subprocess
import time

BASE = Path(__file__).resolve().parent
OUT = BASE / 'reliability_live_arm_token'
OUT.mkdir(exist_ok=False)
outcomes = []
for index in range(1, 11):
    command = ['bash', str(BASE / 'run_zero_reliability_member.sh'), f'{index:02d}']
    started = time.monotonic_ns()
    with (OUT / f'run_{index:02d}.stdout').open('x') as stdout, (
            OUT / f'run_{index:02d}.stderr').open('x') as stderr:
        try:
            process = subprocess.run(command, stdout=stdout, stderr=stderr, timeout=145)
            code = process.returncode
        except subprocess.TimeoutExpired:
            code = 124
    record = dict(index=index, command=command, exit_code=code,
                  started_ns=started, completed_ns=time.monotonic_ns())
    with (OUT / f'run_{index:02d}.invocation.json').open('x') as stream:
        json.dump(record, stream, indent=2)
    outcomes.append(record)
    print(json.dumps(record), flush=True)
    if code:
        break
summary = dict(outcomes=outcomes, passed=sum(r['exit_code'] == 0 for r in outcomes),
               failed=sum(r['exit_code'] != 0 for r in outcomes), not_run=10-len(outcomes))
with (OUT / 'outcomes.json').open('x') as stream:
    json.dump(summary, stream, indent=2)
raise SystemExit(0 if summary['passed'] == 10 else 1)
