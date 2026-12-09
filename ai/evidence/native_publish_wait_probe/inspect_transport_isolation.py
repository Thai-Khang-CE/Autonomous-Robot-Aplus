"""Record descriptors in otherwise separate Fast DDS and Gazebo participants."""
import json
from pathlib import Path
import sys
from time import sleep

mode = sys.argv[1]
if mode == "ros":
    import rclpy
    rclpy.init()
    node = rclpy.create_node("transport_isolation_diagnostic")
elif mode == "gazebo":
    from gz.transport13 import Node
    node = Node()
    node.topic_info("/world/aplus/clock")
else:
    raise SystemExit("expected ros or gazebo")
sleep(0.2)
root = Path("/proc/self")
maps = (root / "maps").read_text().splitlines()
targets = []
for fd in (root / "fd").iterdir():
    try:
        targets.append(fd.readlink().name)
    except FileNotFoundError:
        continue
inodes = {name.removeprefix("socket:[").removesuffix("]") for name in targets
          if name.startswith("socket:[")}
udp_rows = [line.split() for line in (root / "net/udp").read_text().splitlines()[1:]]
print(json.dumps({
    "mode": mode,
    "udp_ipv4_local_endpoints": [row[1] for row in udp_rows if row[9] in inodes],
    "shm_mappings": [line for line in maps if "/dev/shm/" in line],
    "loaded_transport_libraries": [line for line in maps if " r-xp " in line and any(
        lib in line for lib in ("libfastrtps", "libgz-transport", "liblttng")
    )],
}, indent=2))
if mode == "ros":
    node.destroy_node()
    rclpy.try_shutdown()
