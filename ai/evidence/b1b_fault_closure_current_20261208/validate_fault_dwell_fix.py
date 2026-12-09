"""Strict post-fault acceptance for the simulation-time dwell correction."""
import json
from pathlib import Path
import sys

source = Path("/home/nvviet05/robot_aplus_ws/repo/ai/evidence/b1b_fault_closure_current_20261208/validate_fault_current.py")
target = Path("/home/nvviet05/robot_aplus_ws/repo/ai/evidence/b1b_fault_closure_current_20261208/validate_fault_dwell_fix.py")
if target.exists():
    raise SystemExit(f"refusing to overwrite {target}")
text = source.read_text(encoding="utf-8")
anchor = 'fault = document("fault.json")\n'
assert text.count(anchor) == 1
checks = '''fault = document("fault.json")
release = document("fault_release.json")
recovery_start = document("fault_recovery_start.json")
recovery_window = document("fault_recovery_window.json")
assert release["downstream_stop_latched"] is True
assert release["fault_wall"] == fault["wall"] == stop["fault_wall"]
assert release["worker_resume_boundary_wall"] >= stop["independent_abort_latched_wall"]
assert release["worker_resume_signal_sent_wall"] >= release["worker_resume_boundary_wall"]
assert recovery_start["worker_resume_boundary_wall"] == release["worker_resume_boundary_wall"]
assert recovery_start["worker_resume_signal_sent_wall"] == release["worker_resume_signal_sent_wall"]
assert recovery_start["input_recovered_wall"] >= release["worker_resume_signal_sent_wall"]
assert recovery_start["clock_epoch"] == run["clock_epoch"]
assert recovery_window["outcome"] == "observed"
assert recovery_window["required_sim_dwell_s"] == 0.2
assert recovery_window["ground_truth_samples"] >= 4
assert recovery_window["odometry_samples"] >= 4
assert recovery_window["ground_truth_sim_span_s"] >= 0.2
assert recovery_window["odometry_sim_span_s"] >= 0.2
assert recovery_window["ground_truth_states"] == ["emergency_stop"]
assert recovery_window["wheel_targets_all_zero"]
assert recovery_window["final_nonzero_command_count"] == 0
assert recovery_window["clock_epoch"] == run["clock_epoch"]
'''
text = text.replace(anchor, checks, 1)
target.write_text(text, encoding="utf-8")
