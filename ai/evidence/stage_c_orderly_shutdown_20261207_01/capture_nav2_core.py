"""Place diagnostic cores from the owned zero-only Nav2 launcher in its own directory."""
import os
import resource
import subprocess

import verify_stage_c_navigation_prearm as fixture

popen = subprocess.Popen

def launch(*args, **kwargs):
    command = args[0] if args else kwargs.get("args", ())
    if isinstance(command, list) and command[:4] == [
        "ros2", "launch", "robot_aplus_simulation", "stage_c_nav2.launch.py",
    ]:
        kwargs["cwd"] = os.environ["APLUS_NAV2_COREDUMP_DIRECTORY"]
    return popen(*args, **kwargs)

subprocess.Popen = launch
resource.setrlimit(resource.RLIMIT_CORE, (1024**3, 1024**3))
fixture.OBSERVE_S = 15.0
fixture.main()
