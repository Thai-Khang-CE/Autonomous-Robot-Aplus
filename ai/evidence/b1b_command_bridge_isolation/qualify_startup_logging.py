"""Ten independent strict zero-only preflights on the normal Gazebo entrypoint."""
import json
import os
from pathlib import Path
import subprocess
import sys

BASE = Path(__file__).resolve().parent
OUT = BASE / "strict_qualification_startup_logging"
OUT.mkdir()
VALIDATOR = BASE.parent / "prearm_cooperative_server_stop/validate.py"
results = []
for number in range(1, 11):
    run = OUT / f"run_{number:02d}"
    run.mkdir()
    env = {**os.environ, "ROS_DOMAIN_ID": str(119 + number),
           "GZ_PARTITION": f"robot_aplus_qualification_startup_logging_{number:02d}",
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
    shutdown_marker = (run / "launch.log").is_file() and (
        (run / "launch.log").read_text().count("fixture_shutdown stop on update thread") == 1
    )
    passed = test.returncode == validation_code == 0 and shutdown_marker
    record = {
        "run": number, "result": "PASS" if passed else "FAIL",
        "probe_exit": test.returncode, "validator_exit": validation_code,
        "shutdown_on_update_thread": shutdown_marker,
        "argv": args, "ros_domain_id": env["ROS_DOMAIN_ID"],
        "gazebo_partition": env["GZ_PARTITION"],
    }
    results.append(record)
    with (OUT / "outcomes.jsonl").open("a") as stream:
        stream.write(json.dumps(record) + "\n")
    print(json.dumps(record), flush=True)
    if not passed:
        raise SystemExit(1)
