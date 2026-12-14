# Stage B1a+ — Motion safety acceptance

Branch `feat/gazebo-policy-adapter` started from `a19ed28`. Main remains `063012aa6fc618045ee6b0875ef1aaf56db14306`. Watchdog code, ROS supervisor, bridge, URDF/SDF, Stage A/B0/B1a reports and zero-command logs were checked before editing.

| Task | Status | Evidence |
|---|---|---|
| B20 · Inventory | PASS | Initially clean checkout. Confirmed public command route through bridge, watchdog in simulator, DiffDrive on a private guarded topic. |
| B21 · LaserScan | PASS | +Inf opt-in convention. Empty world 360 no-return. Fixture 360 finite returns and max error 5,791 mm against geometry. Unsafe inputs are still rejected in tests. [LaserScan](laser_scan_validation.md) |
| B22 · Preflight | PASS | One publisher on each command route, direct e-stop without ROS, both wheel targets zero, fixture fingerprinted. Simulator locked to ≤0,03 m/s, yaw rate 0, 2 s and XY radius 0,09 m. |
| B23 · Stop from motion | PASS in fixture | Four pulses with real velocity from odom and pose. Candidate timeout, SIGKILL supervisor, SIGKILL bridge and e-stop all stopped. Maximum 0,396 s and 7,18 mm, below the preset 0,85 s and 40 mm. [Measurement table](motion_stop_verification.md) |
| B24 · Pause/resume | PASS against reactivation · FAIL if pause counts toward the deadline | Replayed old candidates did not activate targets. Maximum displacement after latch 0,023 mm. Wall-time including pause/resume until stable odom was 1,124 s, exceeding 0,85 s. |
| B25 · Regression | PASS | Two packages built with colcon. **119 pytest passed, 16,64 s**. Gymnasium and SB3 checker PASS. |

## Commands and logs

- `colcon --log-base …/build-log build --base-paths repo/src --build-base …/build --install-base …/install`: exit 0. Build and install are in a separate evidence directory.
- `timeout -k 12s 50s python ai/scripts/qualify_gazebo_stop.py --phase <phase> --output <dir> --preflight <fingerprint>`: empty scan, preflight and four moving-stop faults exit 0. Live pause probe exit 1 at timing assertion. Separate CSV analysis exit 0 for protection against reactivation and saved the FAIL timing measurement.
- `timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q` with ROS Jazzy sourced, `PYTHONPATH` pointing to `ai/src`, `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` and the existing Poetry interpreter. Exit 0.
- `timeout 90s python ai/scripts/check_environment.py --output …/environment.json`: exit 0. Full logs in `~/robot_aplus_ws/motion_safety_evidence/`.

**NOT RUN:** PPO, SAC, closed-loop navigation, tuning, training, benchmark, turning or braking at other speeds, and hardware. Stopped at B1a+. Results apply only to short forward pulses in the verification fixture. Before MDP reset or closed loop, check the angular velocity envelope, timing/clock consistency, and pause/resume latency limit if that wall-time requirement applies. Publishing authority during the run is checked through topology and isolated domain/partition. No new Gazebo Transport ACL.
