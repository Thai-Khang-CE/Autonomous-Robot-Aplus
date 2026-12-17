"""Exercise plan construction and command parsing without Gazebo or an executable plan."""
import json
from pathlib import Path
import yaml
from robot_aplus_rl import navigation_benchmark_plan as plans
from robot_aplus_rl.benchmark_result_ingestion import _load_frozen_config
from robot_aplus_rl.nav2_runtime_dependencies import verify_navigation_runtime_dependencies
from run_navigation_benchmark import _command
from verify_navigation_safety import build_parser
from collections import Counter

root = Path.cwd()
base = root / "comparison"
config = dict(protocol="comparison/experiment_protocol.yaml", scenario_manifest="comparison/manifest.yaml",
              policy_manifest="comparison/policy_manifest.yaml", runtime_contract="comparison/runtime_contract.yaml",
              nav2_params="comparison/mppi.yaml")
verify_navigation_runtime_dependencies(root / plans.LIFECYCLE_REQUIREMENTS)
_load_frozen_config(root, *(root/config[k] for k in ("scenario_manifest","policy_manifest","protocol","runtime_contract")))
manifest = yaml.safe_load((base/"manifest.yaml").read_bytes())
roster = json.loads((base/"roster.json").read_bytes())
assert {x["scenario_id"]:x["scenario_sha256"] for x in roster["cases"]} == {
    r["scenario_id"]:plans.digest(r) for r in manifest["scenarios"] if r["split"]=="held_out_test"}
profile = yaml.safe_load((base/"experiment_protocol.yaml").read_bytes())["benchmark"]
methods = plans._protocol_methods(profile)
assert methods == ("nav2","sac")
assert plans._policy_runtime_profile(profile) == plans.QUALIFIED_C2_POLICY_RUNTIME_PROFILE
plans.validate_matched_controller(yaml.safe_load((base/"mppi.yaml").read_bytes()),root)
plans._check_assets(root,manifest["scenarios"],{r["layout_id"]:r for r in manifest["layouts"]})
plans._check_freeze(root, plans.sha256_file(base/"manifest.yaml"), manifest["scenarios"],"comparison/routes.json")
held = [r for r in manifest["scenarios"] if r["split"]=="held_out_test"]
assert plans.digest(held)==plans.MATCHED_HASH
checkpoint = yaml.safe_load((base/"policy_manifest.yaml").read_bytes())["checkpoints"][0]
assert plans.sha256_file(Path(checkpoint["path"]))==checkpoint["sha256"]
p = dict(workspace_root=str(root),_plan_path="offline-only",config_paths=config,methods=list(methods),
         checkpoints={"sac":checkpoint}, policy_runtime_profile=profile["policy_runtime_profile"])
entries=plans.build_schedule_entries(held,p["checkpoints"],plans.sha256_file(base/"mppi.yaml"),methods=methods)
plans._validate_schedule_pairs(entries,held,methods=methods)
parser = build_parser()
for row in entries:
    args=parser.parse_args(_command(p,row,Path("offline-only"))[2:])
    assert (args.algorithm or args.navigation_method)==row["method"]
    assert args.software_render_threads==2 and args.nav2_composed
    assert args.retain_nav2_behavior_plugins == (row["method"]=="nav2")
    assert args.nav2_params==base.relative_to(root)/"mppi.yaml"
print(Counter((r["category"],r["method"]) for r in entries))
