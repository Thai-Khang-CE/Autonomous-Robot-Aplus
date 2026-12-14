from pathlib import Path
import subprocess,sys
base=Path(__file__).resolve().parent
raise SystemExit(subprocess.run([sys.executable,str(base/"run_with_clock_guard_attempt5.py"),"ppo08"]).returncode)
