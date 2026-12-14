import sys,os,json
if "robot_aplus_rl.ros_command_supervisor" in sys.orig_argv:
    from rclpy.node import Node
    from time import monotonic_ns,thread_time_ns
    from threading import get_native_id
    from robot_aplus_rl.command_trace import trace_event
    from wait_scope import NativeWaitProbe
    from pathlib import Path
    import rclpy
    marker=os.environ["APLUS_SCHED_MARKER"]
    original_create=Node.create_publisher
    marked=False
    def create(self,msg_type,topic,*a,**kw):
        global marked
        if topic=="/cmd_vel" and not marked:
            local_pid=os.getpid();local_tid=get_native_id();now=monotonic_ns()
            fd=os.open(marker,os.O_WRONLY)
            try:os.write(fd,f"APLUS_SCHED local_pid={local_pid} local_tid={local_tid} mono_ns={now}\n".encode())
            finally:os.close(fd)
            trace_event("diagnostic_scheduler_mapping",marker_path=marker,local_pid=local_pid,local_tid=local_tid,marker_ns=now)
            marked=True
        return original_create(self,msg_type,topic,*a,**kw)
    Node.create_publisher=create
    probe=NativeWaitProbe();original_spin=rclpy.spin_once
    def spin(*a,**kw):
        start=monotonic_ns();cpu=thread_time_ns();probe.begin()
        try:return original_spin(*a,**kw)
        finally:
            probe.end();end=monotonic_ns();cpu=thread_time_ns()-cpu
            if end-start>=10000000:
                trace_event("diagnostic_native_waits",start_ns=start,end_ns=end,cpu_ns=cpu,waits=probe.samples(),dropped=probe.dropped())
    rclpy.spin_once=spin
