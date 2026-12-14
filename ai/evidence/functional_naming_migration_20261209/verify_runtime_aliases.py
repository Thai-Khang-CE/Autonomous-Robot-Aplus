from pathlib import Path
import importlib,json,sys,subprocess,hashlib,ast,re,time
root=Path.cwd();folder=root/"ai/evidence/functional_naming_migration_20261209";plan=json.loads((folder/"naming_plan.json").read_text())
sys.path[:0]=[str(root/"ai/src"),str(root/"ai/scripts")]
checks=[]
for old,new in plan["module_names"].items():
 legacy=importlib.import_module("robot_aplus_rl."+old)
 canonical=importlib.import_module("robot_aplus_rl."+new)
 assert legacy is canonical,(old,new)
 checks.append(dict(old=old,new=new,same_module_object=True))
for old,new in plan["script_names"].items():
 legacy=importlib.import_module(old)
 canonical=importlib.import_module(new)
 assert legacy is canonical,(old,new)
 checks.append(dict(old=old,new=new,same_module_object=True))
symbols=plan["function_names"]
for old,new in symbols.items():
 owner=next(m for m in ["nav2_runtime_dependencies","navigation_benchmark_plan","benchmark_result_ingestion","runtime_source_identity"] if hasattr(importlib.import_module("robot_aplus_rl."+m),new))
 m=importlib.import_module("robot_aplus_rl."+owner)
 assert getattr(m,old) is getattr(m,new)
# Never invoke generators under --help: some legacy generators have no argument parser.
cli=[]
for name in ["prepare_navigation_benchmark","run_navigation_benchmark","verify_navigation_safety","ingest_navigation_results","generate_navigation_scenarios","verify_simulation_readiness"]:
 p=subprocess.run([sys.executable,str(root/"ai/scripts"/(name+".py")),"--help"],capture_output=True,text=True,timeout=35)
 assert p.returncode==0,(name,p.returncode,p.stderr[-600:])
 cli.append(dict(command=name,exit_code=p.returncode))
from ament_index_python.packages import get_package_share_directory
share=Path(get_package_share_directory("robot_aplus_simulation"))
assert "functional_naming_verification_20261209" in str(share),share
assert (share/"launch/navigation_stack.launch.py").is_file()
installed_aliases=[]
for old,new in plan["directory_moves"].items():
 if "/worlds/" not in old:continue
 a=share/"worlds"/Path(old).name;b=share/"worlds"/Path(new).name
 assert a.is_dir() and b.is_dir() and a.resolve()==b.resolve(),(a,b)
 installed_aliases.append(dict(legacy=str(a),canonical=str(b),same_target=True))
record=dict(result="PASS",module_aliases=checks,public_function_aliases=list(symbols),canonical_cli_help=cli,installed_share=str(share),installed_world_aliases=installed_aliases,clock="CLOCK_MONOTONIC",monotonic_ns=time.monotonic_ns(),scope="Import/command-help and installed-path verification only; no ROS nodes, Gazebo simulation, arm or command publication",limitations="Frozen manifest/schema/event/topic spellings deliberately retained. Historical dynamic import tricks are not used as an active API.")
with (folder/"runtime_alias_verification.json").open("x") as f:json.dump(record,f,indent=2)
print(json.dumps(dict(result="PASS",module_objects=len(checks),function_aliases=len(symbols),cli_help=len(cli),installed_aliases=len(installed_aliases)),indent=2))
