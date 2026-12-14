# Stage A implementation report — Offline Policy Integration

Test date 2026-12-01, Ubuntu 24.04.5 WSL2, Python 3.12.3, NumPy 2.5.4, Torch 2.15.0+cpu, Gymnasium 1.4.0, SB3 2.9.2 and pytest 9.2.0. Remote `main` checked at `063012aa6fc618045ee6b0875ef1aaf56db14306`. Local checkout clean at `58e74dd` before operations. Fetched, performed `git merge --ff-only FETCH_HEAD` and created `feat/gazebo-policy-adapter`. Source changes are in the new branch's working tree. PR #3 was merged before Stage A. Local and remote `main` remain at the same verified commit.

| Task | Status | Deliverable and result |
|---|---|---|
| A01 | PASS | CPU PPO/SAC inference runtime, SHA pin and Gymnasium space verification. Both historical checkpoints run successfully. [Runtime verification](policy_runtime_verification.md) |
| A02 | PASS | Eight rays, goal distance/bearing into a float32 11D observation. Synthetic parity tests and real scan replay. [Observation](observation_compatibility.md) |
| A03 | PASS | Action decoding, cap and slew, guard, watchdog and stop state. Tests cross-checked against DiffDrive Xacro. [Safety](safety_validation.md) |
| A04 | PASS | Unit/offline integration tests include invalid scans, timestamps, models and actions. PPO/SAC replay uses recorded scans and synthetic pose/goal/clocks. |
| A05 | PASS analysis | Source, config and discovery evidence inspected. Deterministic reset test **NOT RUN**. See conditions below. |
| A06 | PASS | 90 pytest, pip check, two environment checkers, 800 regression parity steps, two checkpoint replays and diff check. |

## A05 — Deterministic reset conditions

In the readiness evidence, Gazebo Harmonic advertises `/world/aplus/control` (WorldControl) and `set_pose` (Pose) alongside `create` / `remove`. Stage A reread `simulation.launch.py`, both world SDFs, DiffDrive Xacro and `obstacle_patrol.cpp`. Launch uses `gz sim -r`, spawns the model from `robot_description`, and sets `use_sim_time` for relevant nodes. Both worlds set a physics step of 1 ms. The obstacle plugin controls the target using `sin(f × sim_time)` with force based on the current joint position/velocity, so the same target time alone does not guarantee the same obstacle state.

Conditions requiring verification when Stage B is approved:

1. Fix the world hash, seed/geometry, checkpoint SHA, initial pose and twist, goal and frame. Pause and disable the old control path. Confirm reset clocks, wheel/joint velocity, DiffDrive odometry, obstacle state and contact feedback. Pose teleportation addresses only part of these states.
2. Verify services in the correct world and mode. Cross-check `WorldControl` pause/reset/step against the actual clock. Measure 200 physics steps corresponding to 0,2 s under the configuration, checking tick count and timestamps for each call.
3. On epoch changes, discard bridge/TF data from the previous episode. Create a new adapter after confirming reset, wait for fresh synchronized scan, odom and TF. Reestablish the goal's relationship with odom. Repeat the same seed and input over multiple resets, then compare pose, trajectory, contact, observation and timestamps within predefined tolerances.
4. Fix the definitions of success, collision and timeout in Gazebo. The SDF has obstacle contact sensors; there is no evidence of a complete robot collision signal yet. Liveness and stop must be verified before running a live policy.

**NOT RUN:** reset/step service calls, Gazebo deterministic replay measurement, live ROS publisher/watchdog connection, closed-loop navigation, benchmark, training and hardware validation.

## A06 — Evidence and reproduction

This run used the interpreter from the existing Poetry venv in the audit clone and set `PYTHONPATH="$PWD/ai/src"` to point to the Stage A branch source. Verified using `robot_aplus_rl.__file__`. No dependency lock changes or additional package installation.

| Check | Command or source | Result |
|---|---|---|
| Test suite | `timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q` | 90 passed in 18,57 s, exit 0. Includes 48 existing cases and 42 new cases. |
| Versions and dependencies | `python -m pip check`, version imports | Exit 0 |
| Numerical contract | `timeout 90s python ai/scripts/check_environment.py --output …/environment.json` | Gymnasium and SB3 PASS, no warnings. Exit 0 |
| 2D behavior regression | 800 steps with a fixed seed on the local main archive and branch working tree | Digest and reset count match. Exit 0 |
| Checkpoint replay | `timeout 45s python ai/scripts/verify_offline_policy.py` for each checkpoint with a 360-sample scan | PPO and SAC both exit 0, stale returns zero |
| Git integrity | `git diff --check`, comparison of ROS source, evidence and manifests against main | PASS. Change scope limited to Stage A code/test/docs. |

Original logs are outside Git at `~/robot_aplus_ws/stage_a_evidence/`.

| Log | SHA-256 |
|---|---|
| `automated-tests.log` | `053b5b593df903c2ba5d88b2a8860d4992b1fbdc74d1273d260edb3d9a11517d` |
| `environment.json` | `cb82c963c3a95d4cfad763140acbc1413e1a18de7aec706eac763933c26a93d6` |
| `checkpoint-replay.log` | `1b9a030187ee0d01bc804b1511ab34ea94ef09af761a668c5d9d5414b9013e68` |
| `numerical-parity.log` | `f400c41acf7e5707f7fa08ab4a312d6b2a4e0f45f20b969b9a34e3f29ceb7e25` |

Stage A stops for review. Risks before live runtime use include LiDAR distribution shift, saturation of trained actions, deadlines and stop when inference blocks, and deterministic reset with moving obstacles. Checkpoints, old evidence, Overleaf and ROS/Gazebo source remain unchanged.
