import sys,os,json
if "robot_aplus_rl.ros_command_supervisor" in sys.orig_argv:
    from rclpy.node import Node
    from time import monotonic_ns,thread_time_ns
    from threading import get_native_id
    from robot_aplus_rl.command_trace import trace_event
    from wait_scope import NativeWaitProbe
    from pathlib import Path
    import rclpy
    import ctypes
    from robot_aplus_rl import command_trace
    from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs
    seen_clock_threads=set()
    original_clock=RosPolicyInputs._on_gazebo_clock
    def clock_callback(self,message):
        tid=get_native_id()
        if tid not in seen_clock_threads:
            seen_clock_threads.add(tid)
            trace_event("diagnostic_thread_role",role="gazebo_clock_callback",role_tid=tid)
        return original_clock(self,message)
    RosPolicyInputs._on_gazebo_clock=clock_callback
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
            lib=ctypes.PyDLL('/home/nvviet05/robot_aplus_ws/audit_sandbox/libaplus_gil_identity_v2.so')
            fn=lib.aplus_gil_field;fn.argtypes=[ctypes.c_int];fn.restype=ctypes.c_size_t
            fields={name:fn(i) for i,name in enumerate(['gil','cond','mutex','switch_cond','switch_mutex','last_holder','locked','switch_number','native_id_offset','native_id_size'])}
            trace_event("diagnostic_gil_identity",fields=fields)
            trace_event("diagnostic_thread_roles",main_tid=get_native_id(),writer_tid=command_trace._WRITER.native_id,topology_tid=self._inputs._gazebo_topology_thread.native_id)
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
