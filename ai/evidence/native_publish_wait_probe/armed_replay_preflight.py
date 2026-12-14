"""Preflight only. Match the armed observation from the historical run."""
import os
from pathlib import Path
import sys

BASE = Path(__file__).resolve().parent
HARNESS = BASE.parents[2] / "ai/scripts/verify_policy_navigation.py"
EXPECTED = ["--phase", "preflight", "--verify-zero-arm",
            "--zero-arm-observation-seconds", "1.0", "--output"]
if len(sys.argv) != 8 or sys.argv[1:-1] != EXPECTED:
    raise SystemExit("requires the isolated one-second zero-arm preflight")
library = BASE / "libnative_wait_probe.so"
if not library.is_file() or "LD_PRELOAD" in os.environ:
    raise SystemExit("probe missing or unrelated preload active")
source = HARNESS.read_text(encoding="utf-8")
changes = {
    'directory / "supervisor.log", sys.executable,': (
        'directory / "supervisor.log", "/usr/bin/env", '
        f'{("LD_PRELOAD=" + str(library))!r}, "APLUS_NATIVE_WAIT_TRACE=1", sys.executable,'
    ),
    'directory / "approved_policy_fixture.json"': 'directory / "diagnostic_fixture_identity.json"',
    '                requested = monotonic()\n                reply = arm_probe.call_async': (
        '                assert not any(row[4] in {"expired", "simulator_stalled", '
        '"invalid_command", "paused", "qualification_boundary"}\n'
        '                               for row in ground_truth(status_log)), (\n'
        '                    "downstream fault before diagnostic arm"\n'
        '                )\n'
        '                requested = monotonic()\n'
        '                reply = arm_probe.call_async'
    ),
}
for anchor, replacement in changes.items():
    if source.count(anchor) != 1:
        raise SystemExit(f"harness insertion point changed: {anchor}")
    source = source.replace(anchor, replacement)
sys.path.insert(0, str(HARNESS.parent))
__file__ = str(HARNESS)
exec(compile(source, str(HARNESS), "exec"))
