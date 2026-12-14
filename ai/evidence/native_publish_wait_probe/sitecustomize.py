"""Use the existing zero-only guard and add native wait capture in the supervisor."""
import os
from pathlib import Path
import runpy
from time import monotonic_ns, thread_time_ns

if os.environ.get("APLUS_NATIVE_WAIT_TRACE"):
    from native_wait_probe import NativeWaitProbe
    from rclpy.publisher import Publisher
    from robot_aplus_rl.command_trace import trace_event

    probe = NativeWaitProbe()
    publish = Publisher.publish
    sequence = 0

    def trace_publish(self, message):
        global sequence
        if self.topic != "/cmd_vel":
            return publish(self, message)
        sequence += 1
        previous = monotonic_ns()
        cpu_previous = thread_time_ns()
        probe.begin()
        try:
            return publish(self, message)
        finally:
            probe.end()
            finished = monotonic_ns()
            trace_event(
                "native_wait_publish",
                sequence=sequence, clock="CLOCK_MONOTONIC",
                start_ns=previous, end_ns=finished,
                cpu_ns=thread_time_ns() - cpu_previous,
                locks_observed=probe.lock_calls(),
                dropped=probe.dropped(), slow_waits=probe.samples(),
            )


    Publisher.publish = trace_publish

# This guard also exposes a pending-call mmap to the external stack observer.
if os.environ.get("APLUS_DIRECT_PUBLISH_STATE"):
    runpy.run_path(str(Path(__file__).resolve().parents[1] /
                       "actual_disarmed_native/diagnostic/sitecustomize.py"))
