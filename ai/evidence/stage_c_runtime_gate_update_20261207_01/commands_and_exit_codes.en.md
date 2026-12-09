<!-- English translation; original record unchanged. Source: ai/evidence/stage_c_runtime_gate_update_20261207_01/commands_and_exit_codes.md; SHA256: 3f940b27bc628723896182ed3343884c961c2466d90a5539c8bc45b87cda28e4 -->

# Commands and exit codes

- Default zero pre-arm _01: Python import stopped before ROS/Gazebo; exit 1.
- Default zero pre-arm _02: runner exit_code.txt = 0 / result PASS; outer wrapper reported 1 because of an exit CR error; the runner result is unaffected.
- Default zero abort guard _01: runner/process exit 0 / result PASS.
- Default bounded motion stop _01: runner exit 1 / result FAIL no odometry motion before fault.
- Historical D3D12 zero-prearm _04: result FAIL scan_stale; logs retained unchanged.
