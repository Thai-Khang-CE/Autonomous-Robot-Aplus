"""Isolated, read-only Gazebo clock topology probe for the safety inputs."""

import time

from gz.transport13 import Node as GazeboNode
from robot_aplus_rl.gz_topology_probe_trace import GazeboTopologyQueryTrace


def main() -> None:
    node = GazeboNode()
    diagnostic = GazeboTopologyQueryTrace.from_environment()
    sequence = 0
    try:
        while True:
            sequence += 1
            publishers = diagnostic.query(
                "/world/aplus/clock",
                sequence,
                lambda: len(node.topic_info("/world/aplus/clock")[0]),
            )
            print(f"{time.monotonic():.9f} {publishers}", flush=True)
            time.sleep(0.1)
    finally:
        diagnostic.close()


if __name__ == "__main__":
    main()