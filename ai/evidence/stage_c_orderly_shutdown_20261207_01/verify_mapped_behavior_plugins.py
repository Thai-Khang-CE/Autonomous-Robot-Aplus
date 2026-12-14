"""Keep configured Nav2 behavior DSOs loaded for a zero-only lifetime test."""
import os
from pathlib import Path
import subprocess

import verify_stage_c_navigation_prearm as fixture

evidence = Path(__file__).parent
source = Path("src/robot_aplus_simulation/launch/stage_c_nav2.launch.py")
launch_code = source.read_text()
configured = (
    "spin", "back_up", "drive_on_heading", "assisted_teleop", "wait",
)
libraries = [Path("/opt/ros/jazzy/lib") / f"libnav2_{plugin}_behavior.so" for plugin in configured]
assert all(path.is_file() for path in libraries)
existing = os.getenv("LD_PRELOAD", "")
assert not existing, "fixture expects an empty initial LD_PRELOAD"
launch_file = evidence / "stage_c_nav2_retained_behavior.launch.py"
old = '            name=container_name, output="screen",'
assert launch_code.count(old) == 1
preload = ":".join(map(str, libraries))
replacement = old + f'\n            additional_env={{"LD_PRELOAD": "{preload}"}},'
with launch_file.open("x") as stream:
    stream.write(launch_code.replace(old, replacement))

spawn = subprocess.Popen

def launch(*args, **kwargs):
    command = args[0] if args else kwargs.get("args", ())
    if isinstance(command, list) and command[:4] == [
        "ros2", "launch", "robot_aplus_simulation", "stage_c_nav2.launch.py",
    ]:
        return spawn([*command[:2], str(launch_file), *command[4:]], *args[1:], **kwargs)
    return spawn(*args, **kwargs)

subprocess.Popen = launch
fixture.OBSERVE_S = 15.0
fixture.main()
