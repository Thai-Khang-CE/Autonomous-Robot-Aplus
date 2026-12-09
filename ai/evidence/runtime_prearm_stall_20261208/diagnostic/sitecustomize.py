"""Diagnostic fixture: forbid every explicit arm; retain the original readiness checks."""
import sys
if "robot_aplus_rl.ros_command_supervisor" in sys.orig_argv:
    from robot_aplus_rl.ros_command_supervisor import CommandSupervisorNode
    from robot_aplus_rl.command_trace import trace_event
    original_readiness=CommandSupervisorNode._arm_readiness
    def readiness(self, request, response):
        response=original_readiness(self,request,response)
        trace_event("diagnostic_real_readiness", original_success=response.success)
        response.success=False
        response.message="diagnostic observation only; arming forbidden"
        return response
    def deny_arm(self,request,response):
        trace_event("diagnostic_arm_denied")
        response.success=False
        response.message="diagnostic observation only; arming forbidden"
        return response
    CommandSupervisorNode._arm_readiness=readiness
    CommandSupervisorNode._arm=deny_arm
