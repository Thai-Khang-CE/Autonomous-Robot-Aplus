"""Reuse the validated observer and pair it with the zero-arm replay harness."""
from pathlib import Path

base = Path(__file__).resolve().parent
capture = base / "capture.py"
source = capture.read_text(encoding="utf-8")
replacements = {
    'with_name("extended_preflight.py")': 'with_name("armed_loopback_proven_preflight.py")',
    '"--phase", "preflight", "--output", str(output),':
        '"--phase", "preflight", "--verify-zero-arm", "--zero-arm-observation-seconds", '
        '"1.0", "--output", str(output),',
}
for old, new in replacements.items():
    if source.count(old) != 1:
        raise SystemExit(f"capture insertion point changed: {old}")
    source = source.replace(old, new)
exec(compile(source, str(capture), "exec"))
