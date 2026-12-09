"""Exercise orderly Nav2 lifecycle shutdown in the existing zero-only fixture."""
import csv
import json
import os
import subprocess
import time

import verify_stage_c_navigation_prearm as fixture

stop_process_group = fixture._stop_process_group


def stop_after_lifecycle(process, path, **kwargs):
    try:
        if path.name == "nav2.cleanup.json":
            output = path.parent
            with (output / "final_commands.csv").open() as stream:
                commands = list(csv.reader(stream))[1:]
            if (output / "failure_event.json").exists() or not commands or any(
                float(value) != 0 for row in commands for value in row[1:]
            ):
                raise RuntimeError("orderly shutdown diagnostic requires verified zero-only path")
            request = [
                "ros2", "service", "call", "", "nav2_msgs/srv/ManageLifecycleNodes", "{command: 4}",
            ]
            for manager in ("navigation", "localization"):
                now = time.monotonic_ns()
                request[3] = f"/lifecycle_manager_{manager}/manage_nodes"
                try:
                    completed = subprocess.run(
                        request, capture_output=True, text=True, timeout=12.0, check=False,
                    )
                    result = {
                        "returncode": completed.returncode, "stdout": completed.stdout,
                        "stderr": completed.stderr,
                    }
                except subprocess.TimeoutExpired as error:
                    result = {
                        "returncode": None, "timeout": True,
                        "stdout": (error.stdout or b"").decode(errors="replace"),
                        "stderr": (error.stderr or b"").decode(errors="replace"),
                    }
                (output / f"lifecycle_shutdown_{manager}.json").write_text(json.dumps({
                    **result, "command": request, "domain": os.environ.get("ROS_DOMAIN_ID"),
                    "started_ns": now, "completed_ns": time.monotonic_ns(),
                }, indent=2))
    finally:
        return stop_process_group(process, path, **kwargs)


fixture._stop_process_group = stop_after_lifecycle
fixture.OBSERVE_S = 15.0
fixture.main()
