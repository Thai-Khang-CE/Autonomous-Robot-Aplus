from pathlib import Path
import json,csv,hashlib
from robot_aplus_rl.terminal_command_window import verify_terminal_drain
d=Path("ai/evidence/terminal_command_drain_20261209");p=d/"zero_native_timeout_physics2ms_01"
metadata=json.loads((p/"terminal_command_drain.json").read_text())
sup=[json.loads(l) for l in (p/"supervisor.jsonl").read_text().splitlines()]
wd=[json.loads(l) for l in (p/"watchdog.jsonl").read_text().splitlines()]
ground=[]
with (p/"watchdog_status.csv").open() as f:
 for r in csv.DictReader(f):
  values=dict(x.split("=",1) for x in r["status"].split() if "=" in x)
  ground.append(dict(source_wall_s=float(values["wall"]),sim_time_s=float(values["sim"]),
    state=r["status"].split()[0],wheel_targets_zero=values["wheel_targets_zero"]=="true"))
with (p/"clock_samples.csv").open() as f:
 clocks=[(float(r["receipt_wall"]),float(r["simulation_time_s"])) for r in csv.DictReader(f)]
proof=verify_terminal_drain(metadata,sup,wd,ground,clocks)
out=dict(original_run_result="FAIL",offline_replay_result="PASS",native_batch_verification=proof,
 note="Original FAIL retained; derivative verifier correction only, not a new live runtime PASS",
 verifier_sha256=hashlib.sha256(Path("ai/src/robot_aplus_rl/terminal_command_window.py").read_bytes()).hexdigest(),
 original_result_sha256=hashlib.sha256((p/"result.json").read_bytes()).hexdigest())
with (d/"zero_native_timeout_physics2ms_01_offline_replay.json").open("x") as f:json.dump(out,f,indent=2)
print(json.dumps(out,indent=1))
