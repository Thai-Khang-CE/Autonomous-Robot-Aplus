"""Read-only rclpy failure diagnostics; never suppress a subscription exception."""
import os
import faulthandler
import sys
import threading
from time import monotonic

if os.environ.get("ROBOT_APLUS_TRACE_SUBSCRIPTIONS") == "1":
    try:
        from rclpy.executors import Executor
        from rclpy.node import Node
        original_take = Executor._take_subscription
        original_create = Node.create_subscription
        traceback_timer_started = False
        trace_handle = None

        def traced_create(self, msg_type, topic, callback, qos_profile, *args, **kwargs):
            result = original_create(self, msg_type, topic, callback, qos_profile, *args, **kwargs)
            global traceback_timer_started
            if "ros_command_supervisor" in sys.argv[0]:
                if not traceback_timer_started:
                    faulthandler.enable(file=sys.stderr, all_threads=True)
                    traceback_timer_started = True
                print(
                    f"subscription_created wall={monotonic():.9f} pid={os.getpid()} "
                    f"node={self.get_name()} topic={result.topic_name} "
                    f"type={msg_type.__module__}.{msg_type.__name__} "
                    f"qos={getattr(result, 'qos_profile', None)!r} callback={callback!r}",
                    file=sys.stderr, flush=True,
                )
            return result

        def traced_take(self, sub):
            global trace_handle
            if "ros_command_supervisor" in sys.argv[0]:
                if trace_handle is None:
                    path = os.path.join(
                        os.environ.get("ROBOT_APLUS_TRACE_DIR", "/tmp"),
                        f"subscription_takes_{os.getpid()}.csv",
                    )
                    trace_handle = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
                    os.write(trace_handle, b"wall_monotonic,stage,topic,type\n")
                os.write(trace_handle, (
                    f"{monotonic():.9f},before,{sub.topic_name},{sub.msg_type.__name__}\n"
                ).encode())
            try:
                result = original_take(self, sub)
                if trace_handle is not None and "ros_command_supervisor" in sys.argv[0]:
                    os.write(trace_handle, (
                        f"{monotonic():.9f},after,{sub.topic_name},{sub.msg_type.__name__}\n"
                    ).encode())
                return result
            except RuntimeError:
                print(
                    f"subscription_failure wall={monotonic():.9f} pid={os.getpid()} "
                    f"executor={type(self).__name__} thread={threading.current_thread().name} "
                    f"topic={sub.topic_name} type={sub.msg_type.__module__}.{sub.msg_type.__name__} "
                    f"qos={getattr(sub, "qos_profile", None)!r} callback={sub.callback!r} "
                    f"nodes={[n.get_name() for n in self.get_nodes()]}",
                    file=sys.stderr, flush=True,
                )
                raise

        Node.create_subscription = traced_create
        Executor._take_subscription = traced_take
    except Exception as error:
        print(f"diagnostic_initialization_failed={error!r}", file=sys.stderr, flush=True)
