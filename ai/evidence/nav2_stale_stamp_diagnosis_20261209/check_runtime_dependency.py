import json,sys
from pathlib import Path
from robot_aplus_rl.nav2_runtime_dependencies import verify_stage_c_nav2_runtime, Nav2RuntimeError
try:
    result=verify_stage_c_nav2_runtime(Path("ai/configs/stage_c/nav2_runtime_requirements.yaml"))
except Nav2RuntimeError as exc:
    result={"result":"REJECTED","reason":str(exc)}
Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+"\n")
print(json.dumps(result,indent=2))
