# Owner gate integration verification

## Results

PASS for the owner gate and exactly one strict zero-only preflight. Eligible for review to perform a separate 10-run qualification. Motion has not been approved and 10/10 reliability has not been proven. The causes of historical 304,510 ms and publish 318,592 ms remain UNRESOLVED.

## Unprivileged startup

The fixture uses the real supervisor running as user nvviet05. AP_OWNER_MARKER points to an inaccessible tracefs path; the supervisor still initializes and creates the /cmd_vel publisher. The constructor currently does not reference AP_OWNER_MARKER. The privileged PID/TID collector did not run in this cycle. The optional native identity record is written in the user-owned evidence directory; all file-write or GID retrieval errors remain fail-closed in verification mode.

The fixture verifies native GID matches the full endpoint, creates a real second publisher and checks gate rejection, checks rejection of unknown metadata, old process start_ticks and a terminated child. Unknown/stale negative tests must not publish nonzero commands. Fixture result.json records each result. The fake unknown/stale mechanism uses intentional input validation; duplicate publisher and supervisor startup use real ROS.

## One strict integration run

ROS domain 104, discovery LOCALHOST, partition robot_aplus_qualification_latency_strict. Sourced ROS Jazzy, the current workspace and the existing diagnostic bridge overlay. Command in ai/evidence/owner_gate_integration/run.sh; ran strict 104 exactly once, exit 0.

Supervisor PID 843, /proc start_ticks 1141990, boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf. Native GID 010ffb464b033a3e0000000000001a03 uniquely matches the /cmd_vel endpoint, node command_safety_supervisor, namespace /, type geometry_msgs/msg/Twist. PID/start/boot were checked continuously and known metadata was stable for 598,707 ms at the gate, above the 100 ms requirement. Recheck occurred immediately before arm.

A single clock source was checked by preflight; epoch 0. Source watchdog status wall 11428,269783 s, arm trace wall 11428,277165648 s, status age approximately 7,383 ms. Supervisor arm requires clock/sensor/TF feedback and fresh downstream zero_only. Explicit arm requested wall 11428,273316193 s, response accepted at 11428,281581120 s. There was only one arm transition. The probe did not publish candidate velocity. Downstream qualification motion authorization was not activated in the zero-only test.

The supervisor recorded 461 publish calls and returns with none missing; the bridge had 414 callbacks with all six events and the ROS shutdown event. The watchdog received 106 commands and refreshed 106 times, continuous sequence, dropped=0. Count differences outside the lease window are preserved under the tracing semantics documented in the previous report; zero payload is not used to match individual messages.

Maximum lease age 145,170 ms, no expiration. All 33 observed command CSV entries were zero. All supervisor publish payloads were zero, the watchdog had no wheel_targets_zero=false. The timestamped stop event was checked to fall between trigger/ack. Unique ROS /cmd_vel owner, unique Gazebo input and guarded publisher on each branch before/after stop. Raw endpoint, native identity, bridge, clock, supervisor, watchdog and stop logs are retained in strict/.

## Current regression

157 pytest PASS, one matplotlib warning. Both ROS package builds PASS. py_compile and git diff --check PASS, exit code 0. Exact commands in regression.sh, fixture.py, run.sh. Runtime Python 3.12.3, Gazebo 8.15.0, ROS Jazzy, package ros-jazzy-ros-gz-bridge 1.0.25-1noble.20261105.093704, RMW Fast RTPS. The bridge overlay uses the same earlier diagnostic source. Full pipeline overhead has not been quantified; existing instrumentation was used, no scheduler collector run.

No production source changes in this run. Added fixture, runner, validator and report in new evidence. Earlier owner gate changes are preserved and have passed integration. The historical PermissionError failure is preserved in owner_identity/strict, distinct from the current PASS run.

## Gate and Git

Owner gate integration PASS, ready for review of a separate 10-run zero-only qualification. The motion gate remains closed. 10-run qualification and SAC/PPO movement NOT RUN. Watchdog timeout 300 ms and stop threshold 0,85 s unchanged. Zero-only does not evaluate actual moving-stop latency.

Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. The working tree contains earlier changes/untracked entries and new evidence. No commit/push/merge. Exact status and diff summary in ai/evidence/owner_gate_integration/git-status.txt and git-diff-stat.txt. The reviewed full tracked diff is saved as reviewed.patch.


## Qualification and lifecycle update

The new zero-only attempt in ai/evidence/prearm_qualification_finalized stopped at run_02: run_01 fully PASS, run_02 FAIL lifecycle/evidence, run_03–10 NOT RUN. Lease max run_01 114,420 ms, run_02 140,857 ms, no expiration recorded; no nonzero. Run_02 launch return 2, Gazebo orphan and missing watchdog summary leave Gate 1 BLOCKED. This is not considered a watchdog failure in the armed window. Historical expiration 304,510 ms and publish latency 318,592 ms remain UNRESOLVED. See evidence_finalization_verification.md. After the failure, helper cleanup was fixed offline to wait for the entire active process group; 161 pytest and two ROS builds PASS, py_compile/diff check PASS. No integration rerun after the fix, no commit or motion.
