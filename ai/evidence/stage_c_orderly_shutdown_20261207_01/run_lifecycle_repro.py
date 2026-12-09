"""SIGINT only the verified launcher once both zero-motion fixture nodes exist."""
import os
from pathlib import Path
import subprocess
import sys
import time

from verify_stage_c_world_readiness import _stop_process_group

out = Path(sys.argv[1])
with out.with_suffix(".log").open("x") as log:
    launch = subprocess.Popen([
        "ros2", "launch", str(Path(__file__).with_name("lifecycle_repro.launch.py")),
        "compose_manager:=" + sys.argv[2],
    ], stdout=log, stderr=subprocess.STDOUT, env=os.environ, start_new_session=True)
    try:
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline and launch.poll() is None:
            logs = out.with_suffix(".log").read_text()
            if "Creating smoother server" in logs and "Creating and initializing lifecycle service clients" in logs:
                time.sleep(0.5)
                break
            time.sleep(0.1)
        else:
            raise RuntimeError("minimal fixture failed to load both nodes")
    finally:
        _stop_process_group(launch, out.with_suffix(".cleanup.json"), launch_owner_only=True)
