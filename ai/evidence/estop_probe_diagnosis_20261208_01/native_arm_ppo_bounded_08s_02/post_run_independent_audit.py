#!/usr/bin/env python3
"""Independent audit of the corrected-harness PPO 0.8 s raw run."""
import csv
import json
import math
from pathlib import Path
import sys

ROOT=Path("/home/nvviet05/robot_aplus_ws/repo")
RUN=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/"ai/scripts"))
sys.path.insert(0,str(ROOT/"ai/src"))
from verify_policy_navigation import (
    ANGULAR_STOP_ROTATION, ANGULAR_STOP_SPEED, DWELL, STOP_DISTANCE,
    STOP_SPEED, STOP_TIME, verify_stopping,
)
def read_csv(name):
    with (RUN/name).open(newline="",encoding="utf-8") as stream:
        return list(csv.DictReader(stream))
r=json.loads((RUN/"result.json").read_text(encoding="utf-8"))
if r["result"]!="PASS" or r["navigation_method"]!="PPO":
    raise RuntimeError("run result or policy does not match expected bounded PPO PASS")
boot=r["boot_id"]
trigger=r["motion_pulse"]["terminal_trigger_wall"]
deadline=json.loads((RUN/"policy_command_deadline.json").read_text())
if deadline["boot_id"]!=boot or abs(deadline["deadline_monotonic_ns"]/1e9-trigger)>1e-6:
    raise RuntimeError("terminal trigger and deadline are not correlated")
ground=read_csv("gazebo_trajectory.csv")
odom=read_csv("odometry_samples.csv")
commands=read_csv("final_commands.csv")
truth=[(float(x["sim_time_s"]),float(x["source_wall"]),float(x["x"]),float(x["y"]),
        x["state"],x["wheel_targets_zero"].lower()=="true",float(x["yaw"])) for x in ground]
odom_rows=[(float(x["odometry_sim_time_s"]),float(x["receipt_wall"]),float(x["x"]),float(x["y"]),
            float(x["linear_mps"]),float(x["yaw"]),float(x["angular_radps"])) for x in odom]
stop=verify_stopping(truth,odom_rows,trigger)
post=[x for x in ground if float(x["source_wall"])>=trigger]
first_zero=next(x for x in post if x["wheel_targets_zero"].lower()=="true")
if any(x["wheel_targets_zero"].lower()!="true" for x in post
       if float(x["source_wall"])>=float(first_zero["source_wall"])):
    raise RuntimeError("wheel target reactivated after zero latch")
nonzero_after=[x for x in commands if float(x["receipt_wall"])>=trigger and
               (float(x["linear_x"])!=0.0 or float(x["angular_z"])!=0.0)]
if nonzero_after:
    raise RuntimeError("nonzero final command arrived after terminal trigger")
owner=r["supervisor_owner"]
publishers=r["ros_final_publishers"]
if len(publishers)!=1 or publishers[0]["gid"]!=owner["gid"]:
    raise RuntimeError("final ROS publisher ownership is not unique to supervisor")
candidate=r["verified_candidate_endpoint"]
if len(candidate)!=1 or candidate[0]["gid"]!=r["policy"]["worker_identity"]["gid"]:
    raise RuntimeError("policy candidate endpoint does not match worker GID")
if not r["arm"]["supervisor_accepted"] or not r["arm"]["gazebo_accepted"]:
    raise RuntimeError("explicit supervisor and downstream arm did not both succeed")
if r["external_abort"]["returncode"]!=0 or not any(
    e.get("event")=="abort_service_result" and e.get("success") is True
    for e in (json.loads(x) for x in (RUN/"independent_abort_events.jsonl").read_text().splitlines() if x)
):
    raise RuntimeError("independent abort service did not succeed")
watchdog=[json.loads(x) for x in (RUN/"watchdog.jsonl").read_text().splitlines() if x]
watchdog_boots={x.get("boot_id") for x in watchdog if x.get("monotonic_ns")}
if watchdog_boots!={boot}:
    raise RuntimeError("watchdog trace boot identity mismatch")
expired=[x for x in watchdog if "expir" in x.get("event","").lower()]
max_age=max((x.get("command_age_ms",-1) for x in watchdog
             if isinstance(x.get("command_age_ms"),(int,float))),default=-1)
if expired or max_age>300.0:
    raise RuntimeError("watchdog expired or exceeded 300 ms limit")
endpoints=json.loads((RUN/"gazebo_command_endpoints.json").read_text())
topic_counts={x["topic"]:(len(x["publishers"]),len(x["subscribers"])) for x in endpoints["topics"]}
if any(counts!=(1,1) for counts in topic_counts.values()):
    raise RuntimeError("Gazebo command topic ownership is not exclusive")
scenario=r["start_pose_world"]; goal=r["goal_pose_world"]; final=ground[-1]
bearing=lambda x,y: math.atan2(y,x)
wrap=lambda x:(x+math.pi)%(2*math.pi)-math.pi
initial_bearing=bearing(goal["y"]-scenario["y"],goal["x"]-scenario["x"])
final_bearing=bearing(goal["y"]-float(final["y"]),goal["x"]-float(final["x"]))
initial_heading_error=wrap(initial_bearing-scenario["yaw"])
final_heading_error=wrap(final_bearing-float(final["yaw"]))
audit={
 "audit_result":"PASS",
 "run_result_original":"PASS",
 "boot_id":boot,
 "policy_checkpoint_sha256":r["policy"]["checkpoint_sha256"],
 "policy_candidates":r["candidate_count"],
 "nonzero_final_commands_before_stop":r["nonzero_final_command_count"],
 "nonzero_final_commands_after_stop":r["nonzero_final_commands_after_stop"],
 "nonzero_final_commands_after_terminal":len(nonzero_after),
 "unique_supervisor_final_owner":True,
 "candidate_worker_gid_matched":True,
 "arm_supervisor_and_gazebo":True,
 "independent_abort_success":True,
 "gazebo_command_topic_pub_sub_counts":topic_counts,
 "watchdog_expiration_events":len(expired),
 "max_observed_watchdog_command_age_ms":max_age,
 "watchdog_limit_ms":300,
 "target_latch_wall_s_after_trigger":float(first_zero["source_wall"])-trigger,
 "target_reactivation_count":0,
 "stop_acceptance_limits":{"wall_s":STOP_TIME,"dwell_sim_s":DWELL,
  "linear_speed_mps":STOP_SPEED,"angular_speed_radps":ANGULAR_STOP_SPEED,
  "distance_m":STOP_DISTANCE,"rotation_rad":ANGULAR_STOP_ROTATION},
 "independent_stop_verifier":stop,
 "goal_distance_initial_m":r["initial_goal_distance_m"],
 "goal_distance_final_m":r["final_goal_distance_m"],
 "goal_reached":r["goal_reached"],
 "initial_abs_heading_error_rad":abs(initial_heading_error),
 "final_abs_heading_error_rad":abs(final_heading_error),
 "heading_error_reduction_rad":abs(initial_heading_error)-abs(final_heading_error),
 "scope_note":"Bounded B1b policy motion only; no navigation episode, training or benchmark.",
}
out=RUN/"post_run_independent_audit.json"
out.write_text(json.dumps(audit,indent=2)+"\n",encoding="utf-8")
print(json.dumps(audit,indent=2))
