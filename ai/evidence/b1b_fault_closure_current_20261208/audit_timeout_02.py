"""Read-only audit of preserved SAC timeout_02; never changes PASS/FAIL labels."""
import csv,json,pathlib,collections,math
p=pathlib.Path(__file__).resolve().parent/"timeout_02"
load=lambda n:json.loads((p/n).read_text())
read=lambda n:list(csv.DictReader((p/n).open()))
timeline=load("fault_timeline.json")
fault_doc=load("fault.json")
fault=float(fault_doc["wall"])
truth=read("gazebo_pose.csv")
odom=read("odometry.csv")
commands=read("accepted_commands.csv")
candidates=read("candidates.csv")
supervisor=[json.loads(x) for x in (p/"supervisor.jsonl").read_text().splitlines()]
watchdog=[json.loads(x) for x in (p/"watchdog.jsonl").read_text().splitlines()]
physical_stop_wall=float(timeline["confirmed_stopped_gazebo_wall"])
physical_stop_odom_wall=float(timeline["confirmed_stopped_odom_wall"])
zero_wall=float(timeline["zero_observed_ros_wall"])
external_latch_wall=float(timeline["independent_abort_latched_wall"])
post_stop_truth=[r for r in truth if float(r["wall"])>=physical_stop_wall]
base_pose=(float(truth[0]["x"]),float(truth[0]["y"]),float(truth[0]["yaw"]))
stop_pose=next(r for r in truth if float(r["wall"])>=physical_stop_wall)
residual=max(math.hypot(float(r["x"])-float(stop_pose["x"]),float(r["y"])-float(stop_pose["y"])) for r in post_stop_truth)
residual_yaw=max(abs(float(r["yaw"])-float(stop_pose["yaw"])) for r in post_stop_truth)
post_zero_commands=[r for r in commands if float(r["receipt_wall"])>=zero_wall]
post_latch_truth=[r for r in truth if float(r["wall"])>=external_latch_wall]
post_latch_decisions=[r for r in supervisor if r.get("event")=="supervisor_decision" and float(r.get("evaluated_at",0))>=external_latch_wall]
post_latch_candidates=[r for r in candidates if float(r["receipt_wall"])>=external_latch_wall]
first_candidate_wall=float(post_latch_candidates[0]["receipt_wall"]) if post_latch_candidates else None
candidate_window=[r for r in truth if first_candidate_wall is not None and float(r["wall"])>=first_candidate_wall]
ages=[r["command_age_ms"] for r in watchdog if r.get("event")=="command_receive"]
all_decisions_zero=all(float(r.get("output_linear",0))==0 and float(r.get("output_angular",0))==0 for r in post_latch_decisions)
result={
 "classification":"FAIL preserved; offline safety trace audit only",
 "probe_exit":int((p/"probe_exit.txt").read_text()),
 "failure":"post-resume simulation-time dwell assertion at verify_policy_navigation.py:1124",
 "fault":"SIGSTOP on verified SAC worker; reason="+fault_doc["expected_reason"],
 "policy_active_to_fault_s":load("stop_trigger.json")["policy_active_wall_s"],
 "supervisor_zero_decision_after_fault_ms":(float(timeline["supervisor_zero_decision_wall"])-fault)*1000,
 "zero_observed_ros_after_fault_ms":(zero_wall-fault)*1000,
 "confirmed_gazebo_stop_after_fault_ms":(physical_stop_wall-fault)*1000,
 "confirmed_odometry_stop_after_fault_ms":(physical_stop_odom_wall-fault)*1000,
 "unchanged_thresholds":{"watchdog_ms":300,"emergency_stop_s":0.85,"simulation_dwell_s":0.20},
 "watchdog_max_command_age_ms":max(ages),
 "watchdog_expiration_events":sum(r.get("event")=="watchdog_expired" for r in watchdog),
 "final_nonzero_commands_after_zero_observed":sum(float(r["vx"])!=0 or float(r["yaw_rate"])!=0 for r in post_zero_commands),
 "maximum_command_motion_m":max(math.hypot(float(r["x"])-base_pose[0],float(r["y"])-base_pose[1]) for r in truth),
 "maximum_command_motion_yaw_rad":max(abs(float(r["yaw"])-base_pose[2]) for r in truth),
 "post_stop_residual_translation_m":residual,
 "post_stop_residual_rotation_rad":residual_yaw,
 "post_stop_max_odometry_speed_mps":max(abs(float(r["vx"])) for r in odom if float(r["wall"])>=physical_stop_odom_wall),
 "post_stop_max_odometry_yaw_rate_radps":max(abs(float(r["yaw_rate"])) for r in odom if float(r["wall"])>=physical_stop_odom_wall),
 "external_abort_latched":(p/"external_abort.log").read_text().strip()=="data: true",
 "post_external_latch_truth_states":dict(collections.Counter(r["state"] for r in post_latch_truth)),
 "post_external_latch_wheel_targets_all_zero":all(r["wheel_targets_zero"].lower()=="true" for r in post_latch_truth),
 "post_external_latch_supervisor_decisions":dict(collections.Counter(r.get("reason") for r in post_latch_decisions)),
 "post_external_latch_supervisor_outputs_all_zero":all_decisions_zero,
 "post_external_latch_candidates_observed":len(post_latch_candidates),
 "post_external_latch_candidate_observation_sim_span_s":(float(candidate_window[-1]["sim"])-float(candidate_window[0]["sim"])) if len(candidate_window)>1 else None,
 "exact_worker_resume_timestamp":"NOT RECORDED; current harness did not persist fault_released_at",
 "gazebo_clock_observer_exit_codes":[r["returncode"] for r in (json.loads(x) for x in (p/"gazebo_clock.csv.lifecycle.jsonl").read_text().splitlines()) if r["event"]=="wait_returned"],
}
assert result["watchdog_max_command_age_ms"]<300
assert result["watchdog_expiration_events"]==0
assert result["confirmed_gazebo_stop_after_fault_ms"]<850
assert result["confirmed_odometry_stop_after_fault_ms"]<850
assert result["final_nonzero_commands_after_zero_observed"]==0
assert result["post_external_latch_wheel_targets_all_zero"]
assert result["post_external_latch_supervisor_outputs_all_zero"]
out=p/"offline_audit.json"
assert not out.exists(),"refusing to overwrite historical evidence"
out.write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
print(json.dumps(result,indent=2))
