"""Read-only stop-service timing probe; never arms or sends a stop request."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import time

from independent_gazebo_abort import ESTOP_SERVICE, _append_event


def probe(transport, log):
    if not os.environ.get("GZ_PARTITION", "").startswith("robot_aplus_qualification_"):
        raise RuntimeError("requires an isolated qualification Gazebo partition")
    # Exclusive output preserves partial traces on abrupt failure.
    with log.open("x", encoding="utf-8"):
        pass
    _append_event(log, "client_start", transport=transport, request_data=False,
                  service=ESTOP_SERVICE)
    if transport == "cli":
        command = ["gz", "service", "-s", ESTOP_SERVICE, "--reqtype", "gz.msgs.Boolean",
                   "--reptype", "gz.msgs.Boolean", "--timeout", "1500", "--req", "data: false"]
        _append_event(log, "request_launch", command=command)
        started = time.monotonic_ns()
        result = subprocess.run(command, capture_output=True, text=True, timeout=2.5,
                                check=False)
        completed = time.monotonic_ns()
        # A valid false proto3 Boolean can print as an empty response.
        # Exit status alone is insufficient: the plugin trace must also confirm receipt.
        success = result.returncode == 0 and "data: true" not in result.stdout.lower()
        _append_event(log, "request_return", started_ns=started, completed_ns=completed,
                      returncode=result.returncode, stdout=result.stdout, stderr=result.stderr,
                      success=success, transport=transport)
    else:
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.transport13 import Node

        node = Node()  # This process has no subscriptions and cannot block their GIL callbacks.
        _append_event(log, "node_created", transport=transport)
        _append_event(log, "request_launch", service=ESTOP_SERVICE, request_data=False)
        started = time.monotonic_ns()
        ok, response = node.request(ESTOP_SERVICE, Boolean(data=False), Boolean, Boolean, 1500)
        completed = time.monotonic_ns()
        success = bool(ok and response is not None and not response.data)
        _append_event(log, "request_return", started_ns=started, completed_ns=completed,
                      transport_ok=ok, response_data=bool(response and response.data),
                      success=success, transport=transport)
    return 0 if success else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--transport", choices=("cli", "native"), required=True)
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args()
    raise SystemExit(probe(args.transport, args.log))
