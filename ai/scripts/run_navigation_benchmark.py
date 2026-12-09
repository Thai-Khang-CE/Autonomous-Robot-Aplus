#!/usr/bin/env python3
"""Sequential, append-only executor for a frozen Stage C held-out benchmark plan."""
from __future__ import annotations
import argparse,json,math,os,signal,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"ai/src"))
from robot_aplus_rl.navigation_benchmark_plan import (
    BenchmarkPlanError,load_benchmark_plan,validate_plan_current,
)
from robot_aplus_rl.navigation_benchmark_ledger import (
    LedgerError,append_attempt_event,pending_plan_entries,read_attempt_ledger,
)

def _method_for_result(result:dict)->str:
    value=result.get("navigation_method")
    if value is None:
        policy=result.get("policy")
        value=policy.get("algorithm") if isinstance(policy,dict) else policy
    return str(value).strip().lower()

def _classify_attempt(result_status:str|None,outcome:str|None,
                      watchdog_expirations:int|None)->tuple[str,str|None,bool]:
    """Keep navigation outcomes distinct from safety/infrastructure failures."""
    if result_status != "PASS":
        return "FAIL", "runner_result_not_PASS", False
    if outcome == "safety_abort" or (watchdog_expirations or 0) > 0:
        return "FAIL", "safety_abort_requires_review", True
    return "PASS", None, False

def _command(plan:dict,entry:dict,run_dir:Path)->list[str]:
    root=Path(plan["workspace_root"])
    cmd=[sys.executable,str(root/"ai/scripts/verify_navigation_safety.py"),
        "--manifest",plan["config_paths"]["scenario_manifest"],
        "--scenario-id",entry["scenario_id"],"--output",str(run_dir),
        "--qualification-scan-hz","30","--benchmark-navigation","--navigation-episode",
        "--episode-timeout-sim-s","120",
        "--nav2-params",plan["config_paths"]["nav2_params"],
        "--benchmark-plan",str(Path(plan["_plan_path"]).resolve()),
        "--benchmark-entry-id",entry["entry_id"]]
    method=entry["method"]
    if method=="nav2":
        cmd += ["--navigation-method","nav2",
            "--policy-max-linear-mps","0.07","--policy-max-angular-radps","0.15",
            "--nav2-composed","--retain-nav2-behavior-plugins"]
    else:
        checkpoint=plan["checkpoints"][method]
        cmd += ["--algorithm",method,"--checkpoint",checkpoint["path"],
            "--expected-sha256",checkpoint["sha256"],
            "--policy-max-linear-mps","0.07","--policy-max-angular-radps","0.15",
            "--amcl-goal-assistance-enabled"]
    return cmd

def _terminate_runner(process:subprocess.Popen,grace_s:float)->int:
    if process.poll() is not None: return process.returncode
    process.send_signal(signal.SIGINT)
    try: return process.wait(timeout=grace_s)
    except subprocess.TimeoutExpired: pass
    process.send_signal(signal.SIGTERM)
    try: return process.wait(timeout=10)
    except subprocess.TimeoutExpired: pass
    process.send_signal(signal.SIGKILL)
    return process.wait()

def execute_plan(plan_path:Path,*,workspace_root:Path,max_episodes:int|None,
                 external_timeout_s:float,dry_run:bool,confirm_motion:bool)->dict:
    plan=load_benchmark_plan(plan_path)
    root=workspace_root.resolve()
    validate_plan_current(plan,root)
    if plan["protocol_status"]!="user_authorized_working_protocol":
        raise BenchmarkPlanError("plan is not user-authorized")
    if not math.isfinite(external_timeout_s) or external_timeout_s<=0:
        raise BenchmarkPlanError("external wall timeout must be finite and positive")
    if not dry_run and not confirm_motion:
        raise BenchmarkPlanError("held-out motion requires --confirm-held-out-motion")
    if not os.environ.get("ROS_DISTRO","").startswith("jazzy"):
        raise BenchmarkPlanError("source ROS 2 Jazzy before executing the held-out schedule")
    if float(plan["acceptance_limits"]["watchdog_timeout_s"])!=0.3 or float(plan["acceptance_limits"]["emergency_stop_wall_s"])!=0.85:
        raise BenchmarkPlanError("safety limits differ from the immutable working protocol")
    runtime_dependencies = None
    if not dry_run:
        from robot_aplus_rl.nav2_runtime_dependencies import verify_navigation_runtime_dependencies
        runtime_dependencies = verify_navigation_runtime_dependencies(
            root / "ai/configs/navigation_benchmark/nav2_runtime_requirements.yaml")
    output_root=plan_path.resolve().parent
    attempts_root=output_root/"attempts";logs_root=output_root/"launcher_logs"
    if not dry_run:
        attempts_root.mkdir(mode=0o700,exist_ok=True);logs_root.mkdir(mode=0o700,exist_ok=True)
    ledger_path=output_root/"attempts.jsonl"
    ledger=read_attempt_ledger(ledger_path,plan["plan_sha256"])
    pending=pending_plan_entries(plan,ledger)
    if max_episodes is not None: pending=pending[:max_episodes]
    completed=0
    for entry in pending:
        validate_plan_current(plan,root)
        run_dir=attempts_root/entry["entry_id"]
        log_path=logs_root/(entry["entry_id"]+".log")
        if run_dir.exists() or log_path.exists():
            raise LedgerError(f"output already exists; retry/overwrite prohibited: {entry['entry_id']}")
        command=_command({**plan,"_plan_path":str(plan_path.resolve())},entry,run_dir)
        if dry_run:
            print(json.dumps({"entry_id":entry["entry_id"],"scenario_id":entry["scenario_id"],
                "method":entry["method"],"command":command},ensure_ascii=False))
            completed+=1
            continue
        append_attempt_event(ledger_path,plan["plan_sha256"],entry["entry_id"],"attempt_started",
            {"run_directory":str(run_dir),"log_path":str(log_path),"command":command,
             "runtime_dependencies":runtime_dependencies})
        started=time.monotonic()
        returncode=None;timed_out=False
        with log_path.open("xb") as log:
            process=subprocess.Popen(command,cwd=root,env=os.environ.copy(),stdout=log,
                stderr=subprocess.STDOUT,start_new_session=True)
            try: returncode=process.wait(timeout=external_timeout_s)
            except subprocess.TimeoutExpired:
                timed_out=True;returncode=_terminate_runner(process,30)
            log.flush();os.fsync(log.fileno())
        result_path=run_dir/"result.json"
        result=None
        if result_path.is_file():
            try: result=json.loads(result_path.read_text(encoding="utf-8"))
            except (OSError,json.JSONDecodeError): result=None
        status="PASS";reason=None;requires_review=False
        if timed_out: status="FAIL";reason="external_wall_timeout"
        elif returncode!=0: status="FAIL";reason=f"runner_exit_{returncode}"
        elif not isinstance(result,dict): status="FAIL";reason="missing_or_invalid_result_json"
        elif result.get("result")!="PASS": status="FAIL";reason="runner_result_not_PASS"
        elif result.get("scenario_id")!=entry["scenario_id"] or _method_for_result(result)!=entry["method"]:
            status="FAIL";reason="runner_result_identity_mismatch"
        outcome=(result.get("episode",{}).get("outcome") if isinstance(result,dict) and isinstance(result.get("episode"),dict) else None)
        watchdog_expirations=None
        if result_path.is_file():
            try:
                rows=[json.loads(x) for x in (run_dir/"watchdog.jsonl").read_text().splitlines() if x.strip()]
                watchdog_expirations=sum(row.get("event")=="watchdog_expired" for row in rows)
            except Exception: pass
        result_status=result.get("result") if isinstance(result,dict) else None
        if status=="PASS":
            classified,classification_reason,requires_review=_classify_attempt(
                result_status,outcome,watchdog_expirations)
            if classified!="PASS":
                status=classified;reason=classification_reason
        if status=="PASS":
            from robot_aplus_rl.benchmark_result_ingestion import ingest_navigation_runs
            try:
                ingest_navigation_runs([run_dir],workspace_root=root,
                    scenario_manifest=Path(plan["config_paths"]["scenario_manifest"]),
                    policy_manifest=Path(plan["config_paths"]["policy_manifest"]),
                    protocol=Path(plan["config_paths"]["protocol"]),
                    runtime_contract=Path(plan["config_paths"]["runtime_contract"]),
                    expected_split="held_out_test",benchmark_plan_path=plan_path,
                    require_complete_coverage=False)
            except Exception as exc:
                status="FAIL";reason=f"evidence_validation:{type(exc).__name__}:{exc}"
        elapsed=time.monotonic()-started
        finish_payload={"result_status":status,"reason":reason,"runner_returncode":returncode,
            "timed_out":timed_out,"outcome":outcome,"watchdog_expirations":watchdog_expirations,
            "run_directory":str(run_dir),"launcher_log":str(log_path),"elapsed_wall_s":elapsed,
            "result_json_sha256":None,"requires_review":requires_review,
            "runner_result_status":result.get("result") if isinstance(result,dict) else None}
        if result_path.is_file():
            from robot_aplus_rl.navigation_benchmark_plan import sha256_file
            finish_payload["result_json_sha256"]=sha256_file(result_path)
        append_attempt_event(ledger_path,plan["plan_sha256"],entry["entry_id"],"attempt_finished",finish_payload)
        completed+=1
        print(json.dumps({"entry_id":entry["entry_id"],**finish_payload},ensure_ascii=False),flush=True)
        if status!="PASS":
            raise LedgerError(f"stopping after first failed or safety-gated entry {entry['entry_id']}: {reason}")
    ledger=read_attempt_ledger(ledger_path,plan["plan_sha256"])
    finished=sum(s["finished"] or s.get("adopted",False) for s in ledger["states"].values())
    return {"result":"DRY_RUN" if dry_run else "PASS","dry_run":dry_run,"new_entries_run":0 if dry_run else completed,
        "entries_previewed":completed if dry_run else 0,"finished_entries":finished,
        "total_entries":len(plan["entries"]),"remaining_entries":len(plan["entries"])-finished,
        "plan_sha256":plan["plan_sha256"]}

def main()->int:
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan",type=Path,required=True)
    parser.add_argument("--workspace-root",type=Path,default=ROOT)
    parser.add_argument("--max-episodes",type=int,help="bounded batch size; omit only for full remaining plan")
    parser.add_argument("--external-timeout-s",type=float,default=600.0)
    parser.add_argument("--dry-run",action="store_true")
    parser.add_argument("--confirm-held-out-motion",action="store_true")
    args=parser.parse_args()
    if args.max_episodes is not None and args.max_episodes<=0:
        parser.error("--max-episodes must be positive")
    try:
        result=execute_plan(args.plan,workspace_root=args.workspace_root,max_episodes=args.max_episodes,
            external_timeout_s=args.external_timeout_s,dry_run=args.dry_run,confirm_motion=args.confirm_held_out_motion)
    except (BenchmarkPlanError,LedgerError,OSError,ValueError) as exc:
        print(f"Stage C execution stopped: {exc}",file=sys.stderr);return 2
    print(json.dumps(result,indent=2));return 0

if __name__=="__main__": raise SystemExit(main())
