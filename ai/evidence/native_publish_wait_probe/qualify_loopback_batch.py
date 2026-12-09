"""Ten independent strict zero-only preflights on the normal Gazebo entrypoint."""
import json
import os
from pathlib import Path
import subprocess
import sys

BASE = Path(__file__).resolve().parent
OUT = BASE / "loopback_qualification_01"
OUT.mkdir()
VALIDATOR = BASE.parent / "prearm_cooperative_server_stop/validate.py"
results = []
for number in range(1, 11):
    run = OUT / f"run_{number:02d}"
    run.mkdir()
    env = {**os.environ, "ROS_DOMAIN_ID": str(191 + number),
           "GZ_PARTITION": f"robot_aplus_qualification_loopback_{number:02d}",
           "BRIDGE_TRACE_DIR": str(run), "ROBOT_APLUS_TRACE_MODE": "expanded"}
    args = ["timeout", "-k", "6s", "-s", "INT", "85s", sys.executable,
            "ai/scripts/verify_policy_navigation.py", "--phase", "preflight",
            "--verify-zero-arm", "--zero-arm-observation-seconds", "1.0",
            "--output", str(run)]
    with (run / "probe.log").open("x") as log:
        test = subprocess.run(args, env=env, stdout=log, stderr=subprocess.STDOUT)
    validation_code = None
    if test.returncode == 0:
        with (run / "validator.log").open("x") as log:
            validation = subprocess.run([sys.executable, str(VALIDATOR), str(run)],
                                        stdout=log, stderr=subprocess.STDOUT)
            validation_code = validation.returncode
    passed = test.returncode == validation_code == 0
    record = {
        "run": number, "result": "PASS" if passed else "FAIL",
        "probe_exit": test.returncode, "validator_exit": validation_code,
        "argv": args, "ros_domain_id": env["ROS_DOMAIN_ID"],
        "gazebo_partition": env["GZ_PARTITION"],
    }
    results.append(record)
    with (OUT / "outcomes.jsonl").open("a") as stream:
        stream.write(json.dumps(record) + "\n")
    print(json.dumps(record), flush=True)
    if not passed:
        raise SystemExit(1)
