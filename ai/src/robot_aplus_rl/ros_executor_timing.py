"""Optional timing of the inspected Jazzy executor subscription boundaries.

No installed ROS code, QoS, callback group, thread count or dispatch policy is
changed. An async wrapper awaits the original callback exactly once.
"""
from __future__ import annotations
import inspect
from rclpy.executors import SingleThreadedExecutor


class DiagnosticSingleThreadedExecutor(SingleThreadedExecutor):
    def __init__(self, diagnostics, *args, **kwargs):
        # Jazzy's base destructor can run even when an API guard rejects
        # construction before rclpy allocates its SIGINT guard condition.
        self._sigint_gc = None
        parameters=tuple(inspect.signature(SingleThreadedExecutor._take_subscription).parameters)
        if parameters != ("self", "sub"):
            raise RuntimeError("unsupported rclpy subscription-take diagnostic boundary")
        super().__init__(*args, **kwargs)
        self._operation_diagnostics=diagnostics
        self._subscription_descriptors = {}
        diagnostics.metadata["subscription_descriptors"] = []

    def _subscription_label(self, sub):
        # Distinguish the node's TimeSource reader from its own /clock reader.
        # Object identity is local to this process, not an endpoint/message ID.
        if not hasattr(sub, "callback"):  # Minimal unit fixture, not actual ROS.
            return sub.topic_name
        key = id(sub)
        if key not in self._subscription_descriptors:
            if len(self._subscription_descriptors) >= 64:
                raise RuntimeError("subscription diagnostic identity capacity exceeded")
            callback = sub.callback
            label = sub.topic_name + ":" + getattr(
                callback, "__qualname__", type(callback).__qualname__
            ) + "@" + hex(key)
            profile = sub.qos_profile
            descriptor = {
                "local_object_id": hex(key), "topic": sub.topic_name,
                "message_type": sub.msg_type.__module__ + "." + sub.msg_type.__qualname__,
                "callback": getattr(callback, "__qualname__", type(callback).__qualname__),
                "callback_group": type(sub.callback_group).__qualname__,
                "executor": type(self).__qualname__,
                "qos": {name: str(getattr(profile, name)) for name in (
                    "reliability", "durability", "history", "depth", "liveliness",
                )},
                "operation_label": label,
                "identity_scope": "process-local subscription object, not a DDS GID or message ID",
            }
            # Retain the object so Python cannot reuse its ID within this recorder.
            self._subscription_descriptors[key] = (sub, label)
            self._operation_diagnostics.metadata["subscription_descriptors"].append(descriptor)
        return self._subscription_descriptors[key][1]

    def _take_subscription(self, sub):
        label = self._subscription_label(sub)
        execute=self._operation_diagnostics.measure(
            "subscription_take:"+label, super()._take_subscription, sub,
        )
        if execute is None:
            return None

        async def measured_execute():
            return await self._operation_diagnostics.measure_async(
                "subscription_callback:"+label, execute,
            )
        return measured_execute
