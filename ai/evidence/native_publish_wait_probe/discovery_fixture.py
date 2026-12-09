"""Exercise DDS reader discovery in a disarmed zero-only simulator."""
import json
import math
import os
import sys
from pathlib import Path
from time import monotonic, monotonic_ns

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions

BOOT = Path("/proc/sys/kernel/random/boot_id").read_text().strip()


def main():
    if (len(sys.argv) != 2
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or os.environ.get("ROS_STATIC_PEERS")
            or os.environ.get("ROS_DOMAIN_ID") != "218"
            or os.environ.get("GZ_PARTITION") != "robot_aplus_qualification_native_discovery_probe"):
        raise SystemExit("requires the isolated discovery diagnostic domain")
    output = Path(sys.argv[1])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("discovery_diagnostic_reader")
    with output.open("x", encoding="utf-8", buffering=1) as trace:
        def record(event, cycle, **fields):
            trace.write(json.dumps({
                "event": event, "cycle": cycle, "pid": os.getpid(),
                "monotonic_ns": monotonic_ns(), "boot_id": BOOT,
                "clock": "CLOCK_MONOTONIC", **fields,
            }, separators=(",", ":")) + "\n")

        try:
            for cycle in range(8):
                count = 0

                def receive(msg):
                    nonlocal count
                    values = (msg.linear.x, msg.linear.y, msg.linear.z,
                              msg.angular.x, msg.angular.y, msg.angular.z)
                    assert all(math.isfinite(v) and v == 0 for v in values)
                    count += 1
                    if count == 1:
                        record("first_zero_received", cycle)

                sub = node.create_subscription(Twist, "/cmd_vel", receive, 10)
                record("subscription_created", cycle)
                until = monotonic() + 0.65
                while monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=0.04)
                node.destroy_subscription(sub)
                record("subscription_destroyed", cycle, zero_received=count)
                assert count > 0, "reader discovery not verified"
                until = monotonic() + 0.35
                while monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=0.04)
            record("completed", 8)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
