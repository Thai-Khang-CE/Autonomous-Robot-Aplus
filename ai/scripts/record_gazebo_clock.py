"""Record Gazebo world clock in a separate read-only process."""

import signal
import sys
from threading import Event
from time import monotonic

from gz.msgs10.clock_pb2 import Clock
from gz.transport13 import Node

TOPIC = "/world/aplus/clock"


def main() -> None:
    stopped = Event()
    signal.signal(signal.SIGINT, lambda *_: stopped.set())
    node = Node()
    previous = None
    epoch = 0
    sys.stdout.write("receipt_wall,sim_time,epoch\n")
    sys.stdout.flush()

    def record(message: Clock) -> None:
        nonlocal previous, epoch
        sim = message.sim.sec + message.sim.nsec / 1e9
        if previous is not None and sim < previous:
            epoch += 1
        previous = sim
        sys.stdout.write(f"{monotonic():.9f},{sim:.9f},{epoch}\n")
        sys.stdout.flush()

    if not node.subscribe(Clock, TOPIC, record):
        raise RuntimeError(f"failed to subscribe to {TOPIC}")
    try:
        while not stopped.wait(0.1):
            pass
    finally:
        node.unsubscribe(TOPIC)


if __name__ == "__main__":
    main()
