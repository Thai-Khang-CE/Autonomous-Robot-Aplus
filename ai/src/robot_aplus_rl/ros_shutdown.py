"""Cooperative process shutdown without interrupting native message conversion."""
import signal
from threading import Event
import rclpy


def spin_until_stopped(node, *, diagnostics=None):
    has_stop_request = Event()
    def request_stop(_signum, _frame):
        has_stop_request.set()
    previous = {number: signal.getsignal(number) for number in (signal.SIGINT, signal.SIGTERM)}
    try:
        for number in previous:
            signal.signal(number, request_stop)
        while rclpy.ok() and not has_stop_request.is_set():
            if diagnostics is None:
                rclpy.spin_once(node, timeout_sec=0.05)
            else:
                diagnostics.measure("supervisor_spin_once", rclpy.spin_once, node, timeout_sec=0.05)
    finally:
        for number, handler in previous.items():
            signal.signal(number, handler)
