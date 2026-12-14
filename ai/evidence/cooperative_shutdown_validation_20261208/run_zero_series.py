"""Ten consecutive isolated zero-only runs, including verified baseline zero_01."""
import json
from pathlib import Path
import subprocess
import time

BASE = Path(__file__).resolve().parent
records = []
assert json.loads((BASE / 'zero_01/independent_audit.json').read_text())['result'] == 'PASS'
records.append(dict(index=1, exit_code=0, source='existing verified zero_01 of this exact series'))
for index in range(2, 11):
    command = ['bash', str(BASE / 'run_zero_only.sh'), f'zero_{index:02d}']
    started = time.monotonic_ns()
    with (BASE / f'zero_{index:02d}.driver.stdout').open('x') as out, (
            BASE / f'zero_{index:02d}.driver.stderr').open('x') as err:
        result = subprocess.run(command, stdout=out, stderr=err, timeout=145)
        code = result.returncode
        if code == 0:
            result = subprocess.run(
                ['/usr/bin/python3', str(BASE/'audit_runtime.py'), str(BASE/f'zero_{index:02d}'),
                 '--require-zero'], stdout=out, stderr=err, timeout=15)
            code = result.returncode
    record = dict(index=index, command=command, exit_code=code,
                  started_ns=started, completed_ns=time.monotonic_ns())
    with (BASE/f'zero_{index:02d}.invocation.json').open('x') as stream:
        json.dump(record, stream, indent=2)
    records.append(record)
    print(json.dumps(record), flush=True)
    if code != 0:
        break
summary = dict(records=records, passed=sum(r['exit_code']==0 for r in records),
               failed=sum(r['exit_code']!=0 for r in records), not_run=10-len(records))
with (BASE/'zero_series_outcomes.json').open('x') as stream:
    json.dump(summary, stream, indent=2)
raise SystemExit(0 if summary['passed']==10 else 1)
