# Stage C-SIM: offline preparation report

Note: This is a snapshot as of 2026-12-06. Update 2026-12-07: the user finalized the working protocol and authorized Stage C-SIM in Gazebo after the safety gate. The official acceptance specification remains unverified. Benchmark motion had not yet started at the snapshot time; consult the current protocol before continuing.

## Prepared

- Created a pure-Python episode metric aggregator at [gazebo_benchmark_metrics.py](../src/robot_aplus_rl/gazebo_benchmark_metrics.py). It accepts recorded data and does not launch Gazebo, policies, or robot commands.
- Separated attempted runs, valid navigation episodes, and infrastructure failures; collision episode rate is separate from the number of contact events.
- Retained safety abort as a valid outcome; time to goal is calculated only for successful episodes.
- Calculates mean/median path and time-to-goal, SPL against a feasible reference path accounting for footprint, SPL coverage, safety-event totals, outcome counts, and Wilson 95% intervals according to the working protocol.
- Added 16 synthetic unit tests, protocol YAML, and an unfrozen scenario manifest template.
- Updated the inventory to reflect B1b limited technical PASS and the fact that user-supplied Stage C criteria were still not officially approved.

## Actual verification

| Check | Result |
| --- | --- |
| 16 targeted metric tests | PASS, log [pytest_metrics.log](../evidence/stage_c_offline_preparation/run_02/pytest_metrics.log) |
| 228 tests outside `test_week10_protocol.py` | PASS, exit 0; see [pytest log](../evidence/stage_c_offline_preparation/run_03/pytest_excluding_incompatible_week10.log). Three tests in that file were excluded from this session. |
| Full pytest | FAIL/collection requirements unmet: three Week 10 tests encountered an incompatibility where pandas requires NumPy ≥2.0.2 while the shim needed for the ROS/CV extension provides NumPy 1.26.4. See [first attempt](../evidence/stage_c_offline_preparation/run_01/pytest_full.log) and [attempt with ROS setup](../evidence/stage_c_offline_preparation/run_02/pytest_suite_without_week10.log). No dependency was installed or changed. |
| Python compile | PASS for the new module and tests; commands were saved in run evidence after final checks were completed. |
| YAML parse | PASS; the protocol still records motion disabled and the scenario manifest is empty. [validator](../evidence/stage_c_offline_preparation/run_03/validate_offline_artifacts.py) |
| Static checks | PASS: py_compile, YAML/UTF-8/link/whitespace validator and git diff --check; exit codes in [exit_codes.txt](../evidence/stage_c_offline_preparation/run_03/exit_codes.txt). |
| ROS package build | NOT RUN in this C0 session: the changes only added an offline metric module and documentation/YAML, with no ROS/C++ changes in this session. |
| Gazebo, Nav2, PPO/SAC navigation, training/benchmark | NOT RUN. |

The full-scope test before addressing the environment's missing Gymnasium also failed when invoked without the venv path; that was an environment invocation error, not a code test failure. Full pytest subsequently confirmed the NumPy/pandas conflict in three Week 10 tests. Every attempt is preserved in the evidence directory; the excluded tests are not counted as PASS.

Reused environment: Python 3.12.3, Gymnasium 1.4.0, Stable-Baselines3 2.9.2, ROS 2 Jazzy. The targeted test command loads the existing venv site-packages and installs nothing. All command/environment/exits are saved at [run_03](../evidence/stage_c_offline_preparation/run_03/).

## Open conditions before motion

1. Find/review the Stage C acceptance spec source, approver, pilot scope, and thresholds.
2. Finalize goal tolerance, goal hold, timeout, collision/contact, route reference, scenario splits/seeds, checkpoint hashes, and sensor/actuator limits.
3. Separately approve Stage C motion before freezing the manifest and launching a bounded pilot.
4. Resolve or explicitly accept the environment limitation of the three Week 10 tests before calling the full suite PASS.
5. Independently measure abort latch under the expected load; the Stage C checklist explicitly records this as outstanding work.

No navigation rate, collision rate, or Gazebo benchmark was produced by this preparation session. The old B1b result only confirms short motion and stopping on the fixture; PPO/SAC had not reached a goal.
