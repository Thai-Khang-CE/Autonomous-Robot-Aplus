"""Disarmed observer using the normal safety fixture with a 35-second observation.

Keeps the original harness and runtime untouched. This diagnostic cannot issue
an arm request or produce a fixture approval for motion.
"""
from pathlib import Path
import sys

harness = (Path(__file__).resolve().parents[3] / "ai/scripts/verify_policy_navigation.py")
if len(sys.argv) != 5 or sys.argv[1:4] != ["--phase", "preflight", "--output"]:
    raise SystemExit("use only --phase preflight --output DIRECTORY")
DISCOVERY_SCRIPT = Path(__file__).resolve().with_name("discovery_fixture.py")
source = harness.read_text(encoding="utf-8")
anchor = '            event_id = f"preflight-{os.getpid()}"'
if source.count(anchor) != 1:
    raise SystemExit("preflight insertion point changed")
window = """
            observation_start = monotonic()
            observation_end = observation_start + 35.0
            unsafe_states = {
                "expired", "simulator_stalled", "invalid_command",
                "paused", "qualification_boundary",
            }

            def observed_disarmed_window():
                assert verify_owner(), "owner changed during disarmed observation"
                assert gazebo_clock_snapshot()["epoch"] == clock_before_stop["epoch"]
                assert all(v == 0 and w == 0 for _, v, w in accepted)
                assert not any(row[4] in unsafe_states or not row[5]
                               for row in ground_truth(status_log)
                               if row[1] >= observation_start), (
                    "downstream safety fault during disarmed observation"
                )
                return monotonic() >= observation_end

            discovery = process(
                stack, directory / "discovery_reader.log", sys.executable,
                str(DISCOVERY_SCRIPT), str(directory / "discovery_reader.jsonl"),
            )
            wait(observed_disarmed_window, 36.0)
            assert discovery.poll() == 0, "discovery reader did not complete"

            (directory / "disarmed_observation.json").write_text(json.dumps({
                "start_wall": observation_start, "end_wall": monotonic(),
                "required_s": 35.0,
            }, indent=2))
"""
source = source.replace(anchor, window + anchor)

supervisor_anchor = '"-m", "robot_aplus_rl.ros_command_supervisor")'
if source.count(supervisor_anchor) != 1:
    raise SystemExit("supervisor launch insertion point changed")
library = Path(__file__).resolve().with_name("libnative_wait_probe.so")
if not library.is_file() or "LD_PRELOAD" in __import__("os").environ:
    raise SystemExit("native probe missing or an unrelated preload is active")
original = 'directory / "supervisor.log", sys.executable,'
if source.count(original) != 1:
    raise SystemExit("supervisor exec insertion point changed")
command = ('directory / "supervisor.log", "/usr/bin/env", '
           f'{("LD_PRELOAD=" + str(library))!r}, "APLUS_NATIVE_WAIT_TRACE=1", sys.executable,')
source = source.replace(original, command)

source = source.replace('directory / "approved_policy_fixture.json"',
                        'directory / "diagnostic_fixture_identity.json"')
sys.path.insert(0, str(harness.parent))
__file__ = str(harness)
exec(compile(source, str(harness), "exec"))
