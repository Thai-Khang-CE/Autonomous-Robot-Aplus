"""Isolated, read-only Gazebo clock topology probe for the safety inputs."""

from time import monotonic, sleep

from gz.transport13 import Node as GazeboNode


def main() -> None:
    node = GazeboNode()
    while True:
        try:
            publishers = len(node.topic_info("/world/aplus/clock")[0])
        except Exception:
            publishers = 0
        print(f"{monotonic():.9f} {publishers}", flush=True)
        sleep(0.1)


if __name__ == "__main__":
    main()
