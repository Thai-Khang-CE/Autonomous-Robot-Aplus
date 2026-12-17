#!/usr/bin/env python3
"""Freeze an immutable Stage C held-out schedule after static acceptance checks."""
from __future__ import annotations
import argparse, json, sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"ai/src"))
from robot_aplus_rl.navigation_benchmark_plan import BenchmarkPlanError, prepare_navigation_benchmark_plan

def main()->int:
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace-root",type=Path,default=ROOT)
    parser.add_argument("--output-dir",type=Path,required=True)
    parser.add_argument("--watchdog-plugin",type=Path,required=True,
                        help="exact built plugin used by the current Gazebo overlay")
    parser.add_argument("--protocol", default=None,
                        help="reviewed protocol YAML path relative to the workspace")
    parser.add_argument("--scenario-manifest", default=None,
                        help="reviewed scenario manifest path relative to the workspace")
    parser.add_argument("--policy-manifest", default=None,
                        help="reviewed policy manifest path relative to the workspace")
    parser.add_argument("--runtime-contract", default=None,
                        help="reviewed runtime contract path relative to the workspace")
    parser.add_argument("--nav2-params", default=None,
                        help="full Nav2 parameters for a common three-method protocol")
    parser.add_argument("--localization-params", default=None,
                        help="AMCL-only parameters for a PPO/SAC-only protocol")
    parser.add_argument("--freeze-verification", default=None,
                        help="route-freeze receipt path relative to the workspace")
    parser.add_argument("--supersede-prelaunch-failure",type=Path,action="append",default=[],
                        help="carry forward a verified no-arm/no-motion prelaunch failure result.json or launcher log")
    parser.add_argument("--supersede-runtime-failure",type=Path,action="append",default=[],
                        help="preserve one verified runtime failure with no navigation outcome while scheduling its replacement entry")
    parser.add_argument("--adopt-verified-result",type=Path,nargs=2,action="append",default=[],
                        metavar=("RESULT_JSON","VALIDATION_RECEIPT"),
                        help="adopt one complete prior held-out episode only after raw-evidence revalidation")
    parser.add_argument("--historical-disposition-plan",type=Path,
                        help="prior frozen plan that already revalidated historical completed results")
    parser.add_argument("--historical-prior-result",type=Path,action="append",default=[],
                        help="retain a previously revalidated result as historical; do not score it in this runtime campaign")
    parser.add_argument("--historical-prior-failure",type=Path,action="append",default=[],
                        help="retain a prior failed result or launcher log while scheduling the campaign anew")
    args=parser.parse_args()
    config_paths = {
        key: value for key, value in {
            "protocol": args.protocol,
            "scenario_manifest": args.scenario_manifest,
            "policy_manifest": args.policy_manifest,
            "runtime_contract": args.runtime_contract,
            "nav2_params": args.nav2_params,
            "localization_params": args.localization_params,
        }.items() if value is not None
    }
    try:
        plan=prepare_navigation_benchmark_plan(
            args.workspace_root,args.output_dir,args.watchdog_plugin,
            config_paths=config_paths or None,
            freeze_verification_path=args.freeze_verification,
            supersede_prelaunch_failures=args.supersede_prelaunch_failure,
            supersede_runtime_failures=args.supersede_runtime_failure,
            adopt_verified_results=[tuple(row) for row in args.adopt_verified_result],
            historical_prior_results=args.historical_prior_result,
            historical_prior_failures=args.historical_prior_failure,
            historical_disposition_plan_path=args.historical_disposition_plan)
    except (BenchmarkPlanError,OSError,ValueError) as exc:
        print(f"Stage C plan rejected: {exc}",file=sys.stderr)
        return 2
    print(json.dumps({"result":"PASS","plan_sha256":plan["plan_sha256"],
        "schedule_sha256":plan["schedule_sha256"],"entries":len(plan["entries"]),
        "scenario_counts":plan["scenario_counts"],
        "official_acceptance_specification":plan["official_capstone_acceptance_specification"],
        "superseded_prelaunch_failures":plan["superseded_prelaunch_failure_count"],
        "superseded_runtime_failures":plan.get("superseded_runtime_failure_count",0),
        "adopted_prior_results":len(plan.get("adopted_prior_results",[])),
        "historical_prior_results":len(plan.get("historical_prior_results",[])),
        "historical_prior_failures":len(plan.get("historical_prior_failures",[])),
        "amcl_runtime":plan.get("amcl_runtime"),
        "path":str(args.output_dir.resolve()/"benchmark_plan.json")},indent=2))
    return 0
if __name__=="__main__":
    raise SystemExit(main())
