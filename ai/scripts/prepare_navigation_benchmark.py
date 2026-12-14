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
    parser.add_argument("--supersede-prelaunch-failure",type=Path,action="append",default=[],
                        help="carry forward a verified no-arm/no-motion prelaunch failure result.json or launcher log")
    parser.add_argument("--adopt-verified-result",type=Path,nargs=2,action="append",default=[],
                        metavar=("RESULT_JSON","VALIDATION_RECEIPT"),
                        help="adopt one complete prior held-out episode only after raw-evidence revalidation")
    args=parser.parse_args()
    try:
        plan=prepare_navigation_benchmark_plan(
            args.workspace_root,args.output_dir,args.watchdog_plugin,
            supersede_prelaunch_failures=args.supersede_prelaunch_failure,
            adopt_verified_results=[tuple(row) for row in args.adopt_verified_result])
    except (BenchmarkPlanError,OSError,ValueError) as exc:
        print(f"Stage C plan rejected: {exc}",file=sys.stderr)
        return 2
    print(json.dumps({"result":"PASS","plan_sha256":plan["plan_sha256"],
        "schedule_sha256":plan["schedule_sha256"],"entries":len(plan["entries"]),
        "scenario_counts":plan["scenario_counts"],
        "official_acceptance_specification":plan["official_capstone_acceptance_specification"],
        "superseded_prelaunch_failures":plan["superseded_prelaunch_failure_count"],
        "adopted_prior_results":len(plan.get("adopted_prior_results",[])),
        "path":str(args.output_dir.resolve()/"benchmark_plan.json")},indent=2))
    return 0
if __name__=="__main__":
    raise SystemExit(main())
