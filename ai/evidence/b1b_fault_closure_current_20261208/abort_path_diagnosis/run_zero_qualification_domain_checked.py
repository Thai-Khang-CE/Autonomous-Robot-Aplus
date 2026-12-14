"""Ten isolated current-source zero-only checks; stop at the first failure."""
import json
from pathlib import Path
import subprocess
import time

BASE = Path(__file__).resolve().parent
OUT = BASE / "zero_qualification_domain_checked"
OUT.mkdir(exist_ok=False)
results = []
for index in range(1, 11):
    command = ["bash", str(BASE / "run_qualification_member_domain_checked.sh"), f"{index:02d}"]
    started = time.monotonic_ns()
    with (OUT / f"run_{index:02d}.stdout").open("x") as stdout, (
            OUT / f"run_{index:02d}.stderr").open("x") as stderr:
        completed = subprocess.run(command, stdout=stdout, stderr=stderr, timeout=110)
    row = {"run": index, "command": command, "exit_code": completed.returncode,
           "started_monotonic_ns": started, "completed_monotonic_ns": time.monotonic_ns()}
    results.append(row)
    with (OUT / f"run_{index:02d}.result.json").open("x") as stream:
        json.dump(row, stream, indent=2)
    print(json.dumps(row), flush=True)
    if completed.returncode != 0:
        break
with (OUT / "outcomes.json").open("x") as stream:
    json.dump({"results": results, "requested_runs": 10,
               "passed": sum(r["exit_code"] == 0 for r in results),
               "not_run": 10-len(results)}, stream, indent=2)
raise SystemExit(0 if len(results) == 10 and all(r["exit_code"] == 0 for r in results) else 1)
