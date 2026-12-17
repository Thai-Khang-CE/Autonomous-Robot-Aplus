"""Coordinate Nav2 lifecycle transitions only after DDS endpoints are discovered."""
import time

from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
import rclpy

MANAGERS = ('localization', 'navigation')


def manager(node, kind):
    return node.create_client(ManageLifecycleNodes, f'/lifecycle_manager_{kind}/manage_nodes')


def wait_for_amcl_service(node):
    """Confirm a round trip before requesting the localization transition."""
    client = node.create_client(GetState, '/amcl/get_state')
    try:
        for _ in range(3):
            if not client.wait_for_service(timeout_sec=2):
                continue
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=2)
            if future.done() and future.result() is not None:
                return
            future.cancel()
        raise TimeoutError(client.srv_name)
    finally:
        node.destroy_client(client)


def startup(node, wait_for_tf):
    clients = [manager(node, kind) for kind in MANAGERS]
    for client in clients:
        if not client.wait_for_service(timeout_sec=15):
            raise TimeoutError(client.srv_name)
    # Launching many Nav2 processes at once can race service reply discovery.
    deadline = time.monotonic()+2
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    wait_for_amcl_service(node)
    for i, client in enumerate(clients):
        if i == 1:
            wait_for_tf()
        request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30)
        if not future.done() or not future.result().success:
            raise RuntimeError(client.srv_name)


def shutdown(clients, result, out):
    with (out/'shutdown.log').open('w') as f:
        for kind in reversed(MANAGERS):
            client = clients[kind]
            if client.wait_for_service(timeout_sec=2):
                try:
                    req = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
                    print(kind, result(client.call_async(req), 20).success, file=f, flush=True)
                except Exception as exc:
                    print(kind, str(exc), file=f, flush=True)
