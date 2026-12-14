"""Isolated Gazebo clock subscriber; emits bounded CLOCK_MONOTONIC status records."""

import json
import os
from pathlib import Path
from time import monotonic_ns, sleep

from gz.msgs10.clock_pb2 import Clock
from gz.transport13 import Node as GazeboNode
from robot_aplus_rl.gz_clock_status import ClockEpochMonitor


def _boot_id() -> str:
    return Path("/proc/sys/kernel/random/boot_id").read_text(encoding="ascii").strip()


def main() -> int:
    try:
        boot_id = _boot_id()
        node = GazeboNode()
        tracker = ClockEpochMonitor(boot_id, os.getpid())

        def on_clock(message) -> None:
            try:
                tracker.receive(message.sim.sec, message.sim.nsec)
            except Exception:
                tracker.receive(None, None)

        if not node.subscribe(Clock, "/world/aplus/clock", on_clock):
            raise RuntimeError("Gazebo world clock subscription failed")
    except Exception as error:
        print(json.dumps({
            "schema": 1, "event": "startup_error",
            "error": f"{type(error).__name__}: {error}",
        }), flush=True)
        return 2

    last_sequence = 0
    while True:
        status = tracker.snapshot()
        if status is not None and status["sequence"] != last_sequence:
            status["emitted_monotonic_ns"] = monotonic_ns()
            print(json.dumps(status, separators=(",", ":")), flush=True)
            last_sequence = status["sequence"]
        sleep(0.01)


if __name__ == "__main__":
    raise SystemExit(main())
