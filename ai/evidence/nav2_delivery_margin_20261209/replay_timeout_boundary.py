import csv,json,sys
from pathlib import Path
sys.path.insert(0,"ai/scripts")
from robot_aplus_rl.stage_c_episode import benchmark_arm_sim_time_s_from_event, watchdog_episode_timeout_is_valid
from robot_aplus_rl.stage_c_readiness import parse_watchdog_status
from verify_policy_navigation import verify_stopping
p=Path("ai/evidence/nav2_delivery_margin_20261209/nav2_validation_episode120")
trace=[json.loads(x) for x in (p/"watchdog.jsonl").read_text().splitlines()]
arm=next(x for x in trace if x["event"]=="armed")
timeout=next(x for x in trace if x["event"]=="episode_timeout")
identity=dict(expected_boot_id=arm["boot_id"],expected_epoch=arm["epoch"],expected_process_id=arm["pid"])
start=benchmark_arm_sim_time_s_from_event(arm,**identity)
rows=list(csv.DictReader((p/"watchdog_status.csv").open()))
row=next(x for x in rows if x["status"].startswith("episode_timeout "))
status=parse_watchdog_status(row["status"])
valid=watchdog_episode_timeout_is_valid(status,now_wall_s=float(row["receipt_wall"]),
 episode_start_sim_s=start,timeout_sim_s=120.,**identity)
assert valid and timeout["sim_ns"]-arm["sim_ns"]==120_000_000_000
truth=[]
for x in rows:
 s=parse_watchdog_status(x["status"])
 if s is None:continue
 f=dict(t.split("=",1) for t in x["status"].split()[1:])
 truth.append((s.simulation_time_s,s.source_wall_s,float(f["x"]),float(f["y"]),
               s.state,s.wheel_targets_zero,float(f["yaw"])))
odo=list(csv.DictReader((p/"odometry_samples.csv").open()))
odom=[(float(x["odometry_sim_time_s"]),float(x["receipt_wall"]),float(x["x"]),float(x["y"]),
       float(x["linear_mps"]),float(x["yaw"]),float(x["angular_radps"])) for x in odo]
trigger=timeout["monotonic_ns"]/1e9
try:
 stop=dict(result="PASS",metrics=verify_stopping(truth,odom,trigger,require_pre_fault_motion=True))
except Exception as exc:
 stop=dict(result="FAIL",reason=repr(exc))
final=list(csv.DictReader((p/"final_commands.csv").open()))
nonzero_after=sum(float(x["receipt_wall"])>=trigger and
                 (float(x["linear_x"])!=0 or float(x["angular_z"])!=0) for x in final)
result=dict(scope="offline replay only; historical raw run remains FAIL",
 original_run_result=json.loads((p/"result.json").read_text())["result"],
 native_elapsed_sim_ns=timeout["sim_ns"]-arm["sim_ns"],
 corrected_timeout_status_valid=valid,stop_replay=stop,
 final_nonzero_observer_receipts_after_native_timeout=nonzero_after)
out=p.parent/"timeout_boundary_offline_replay.json"
with out.open("x") as f:json.dump(result,f,indent=2)
print(json.dumps(result,indent=2))
