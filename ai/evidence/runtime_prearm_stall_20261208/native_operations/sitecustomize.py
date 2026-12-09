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

    from rclpy.executors import Executor
    import rclpy
    def timed(original,phase):
        def call(*a,**kw):
            start=monotonic_ns();cpu=thread_time_ns()
            try:return original(*a,**kw)
            finally:
                end=monotonic_ns()
                if end-start>=10000000:
                    entity=a[1] if len(a)>1 else None
                    trace_event("diagnostic_slow_operation",phase=phase,topic=getattr(entity,"topic_name",None),start_ns=start,end_ns=end,cpu_ns=thread_time_ns()-cpu)
        return call
    for name in ("_take_subscription","wait_for_ready_callbacks","add_node","remove_node"):
        setattr(Executor,name,timed(getattr(Executor,name),name))
    rclpy.spin_once=timed(rclpy.spin_once,"spin_once")
    import gc
    gc_start={}
    def gc_event(phase,info):
        if phase=="start":gc_start["time"]=monotonic_ns()
        elif "time" in gc_start:
            start=gc_start.pop("time");end=monotonic_ns()
            if end-start>10000000:trace_event("diagnostic_gc",start_ns=start,end_ns=end,info=info)
    gc.callbacks.append(gc_event)

    import ctypes
    from wait_scope import NativeWaitProbe
    probe=NativeWaitProbe()
    outer_spin=rclpy.spin_once
    def scoped_spin(*a,**kw):
        start=monotonic_ns();cpu=thread_time_ns();probe.begin()
        try:return outer_spin(*a,**kw)
        finally:
            probe.end();end=monotonic_ns();cpu=thread_time_ns()-cpu
            if end-start>=10000000:
                trace_event("diagnostic_native_waits",start_ns=start,end_ns=end,cpu_ns=cpu,waits=probe.samples(),dropped=probe.dropped())
    rclpy.spin_once=scoped_spin
