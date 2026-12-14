import sys
if "robot_aplus_rl.ros_command_supervisor" in sys.orig_argv:
    from rclpy.node import Node
    from time import monotonic_ns,thread_time_ns
    from robot_aplus_rl.command_trace import trace_event
    original_create=Node.create_subscription
    def create(self,msg_type,topic,callback,*args,**kwargs):
        trace_event("diagnostic_callback_registered",topic=topic,callback=getattr(callback,"__qualname__",repr(callback)))
        def invoke(*a,**kw):
            start=monotonic_ns();cpu=thread_time_ns()
            try:return callback(*a,**kw)
            finally:
                end=monotonic_ns()
                if end-start>=10000000:
                    trace_event("diagnostic_slow_callback",topic=topic,callback=getattr(callback,"__qualname__",repr(callback)),start_ns=start,end_ns=end,cpu_ns=thread_time_ns()-cpu)
        return original_create(self,msg_type,topic,invoke,*args,**kwargs)
    Node.create_subscription=create
